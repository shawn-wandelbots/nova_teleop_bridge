#!/usr/bin/env python3
"""DEV stand-in robot: lets the headset app be tried on a normal PC, with no robot.

    python3 tools/dev_robot.py            # then pick the robot called "DEV" in the headset app

What runs here is the real robot-side code (robot/teleop_service.py: control page, session
gate, readiness checks; robot/teleop_bridge.py: the data port; robot/discovery.py: the network
search). Only the robot itself is replaced by FakeRobot from tests/test_service.py.

It can NOT reach a real robot:
  * every robot service address is fixed to a stand-in on this PC's loopback (127.0.0.1);
    there is no option to change them
  * the bridge is started by the service in its own test mode; its "live" mode only writes
    to 127.0.0.1, to a port nobody listens on
  * the robot's own teleop ports (25618, 25619, 15000, 51000) are refused

Failures can be acted out while it runs. Type a command and press Enter:

    vanish            the robot stops answering the network search and the headset hellos
    appear            ... and answers again
    stall             the data stream is frozen (the control page shows it as stalled)
    unstall           ... and runs again
    refuse on|off     the robot refuses to enter teleoperation mode
    x on|off          the robot reports one-arm-per-grip ("incremental") mode on or off
    head on|off       on: the head mode chosen in the headset sticks; off: the robot keeps following
    move <ip>         the robot answers from another address of this PC (add one first, e.g.
                      "sudo ip addr add 192.168.x.y/24 dev <nic>"); the control page moves too
    status            what the stand-in sees now
    quit

The robot-side "follow the headset to a new address" rule (same session id and word) is built
into this file too, so the stand-in behaves like the hardened robot code.
"""
from __future__ import annotations

import argparse
import os
import select
import signal
import socket
import sys
import tempfile
import threading
import time
from http.server import ThreadingHTTPServer

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from robot import discovery  # noqa: E402
from robot import session as sess  # noqa: E402
from robot import teleop_service as ts  # noqa: E402
from tests.test_service import FakeRobot  # noqa: E402

FORBIDDEN_PORTS = (25618, 25619, 15000, 51000)
DEV_MODEL = "DEV"
DEV_ROBOT_ID = "dev0"


def log(msg):
    print("[dev_robot] " + msg, flush=True)


def free_loopback_udp_port(start=39700):
    for port in range(start, start + 200):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind(("127.0.0.1", port))
            return port
        except OSError:
            continue
        finally:
            s.close()
    raise RuntimeError("no free port")


class DevState:
    """What the operator of this stand-in switched on. Read by the threads, changed by the console."""

    def __init__(self):
        self.vanished = False
        self.stalled = False
        self.new_ip = None               # set by "move": the gate thread applies it
        self.ip = "0.0.0.0"
        self.lock = threading.Lock()


class DevGate(ts.Gate):
    """The real Gate, plus: it can be silenced and moved, and it follows a headset that keeps
    its session id and word but comes from a new address."""

    def __init__(self, svc, args, dev):
        super().__init__(svc, args)
        self.dev = dev

    def _apply_move(self):
        with self.dev.lock:
            ip, self.dev.new_ip = self.dev.new_ip, None
        if ip is None:
            return
        new = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            new.bind((ip, self.session_port))
        except OSError as e:
            new.close()
            log("cannot move to %s: %s" % (ip, e))
            return
        new.setblocking(False)
        self.udp.close()
        self.udp = new
        self.a.listen_ip = ip
        if self.httpd is not None:
            old, self.httpd = self.httpd, None
            old.shutdown()
            old.server_close()
            try:
                self.httpd = ThreadingHTTPServer((ip, self.web_port), ts.Handler)
                self.httpd.daemon_threads = True
                threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
            except OSError as e:
                log("control page could not move: %s" % e)
        with self.dev.lock:
            self.dev.ip = ip
        log("moved: now answering from %s" % ip)

    def step(self, timeout=0.5):
        self._apply_move()
        super().step(timeout)

    def _on_datagram(self, data, ip, now):
        if self.dev.vanished:
            return
        try:
            kind, sid, word, arg = sess.unpack_ex(data)
        except ValueError:
            return
        if (kind in (sess.HELLO, sess.COMMAND, sess.BYE) and self.peer and self.peer[1] == sid
                and self.peer[0] != ip and word == self.svc.word):
            self.peer = (ip, sid)                   # same headset, new address: carry on, page stays unlocked
            self.last_hello = now
            log("headset followed to a new address (same session and word)")
        super()._on_datagram(data, ip, now)


class DevDiscovery(threading.Thread):
    """Answers the network search as the robot called DEV. Receives on all addresses (so the
    broadcast probe arrives) and answers from the address chosen with "move"."""

    def __init__(self, svc, dev, port, data_port):
        super().__init__(daemon=True)
        self.svc, self.dev = svc, dev
        self.resp = discovery.DiscoveryResponder(
            data_port, lambda: (discovery.MODE_PUBLISH if svc.bridge_mode == "live" else discovery.MODE_DRY_RUN,
                                False), model=DEV_MODEL, robot_id=DEV_ROBOT_ID)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind(("0.0.0.0", port))
        self.port = self.rx.getsockname()[1]
        self.tx = None
        self.tx_ip = None
        self.stop = False

    def _sender(self):
        ip = self.dev.ip
        if self.tx is None or self.tx_ip != ip:
            if self.tx is not None:
                self.tx.close()
            self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.tx.bind((ip, 0))
            self.tx_ip = ip
        return self.tx

    def run(self):
        while not self.stop:
            r, _, _ = select.select([self.rx], [], [], 0.3)
            if not r:
                continue
            try:
                data, addr = self.rx.recvfrom(2048)
            except OSError:
                continue
            if self.dev.vanished:
                continue
            reply = self.resp.handle(data, addr[0], addr[1], time.monotonic())
            if reply is not None:
                try:
                    self._sender().sendto(reply, addr)
                except OSError as e:
                    log("discovery reply failed: %s" % e)


def console(dev, svc, gate, stop):
    help_text = "commands: vanish appear stall unstall refuse on|off x on|off head on|off move <ip> status quit"
    print(help_text, flush=True)
    for line in sys.stdin:
        parts = line.split()
        if not parts:
            continue
        cmd = parts[0].lower()
        if cmd == "vanish":
            dev.vanished = True
            log("robot vanished: no answers to the search or to hellos")
        elif cmd == "appear":
            dev.vanished = False
            log("robot is back")
        elif cmd in ("stall", "unstall"):
            dev.stalled = cmd == "stall"
            b = svc.bridge
            if b is not None and b.poll() is None:
                os.kill(b.pid, signal.SIGSTOP if dev.stalled else signal.SIGCONT)
            log("stream %s" % ("frozen" if dev.stalled else "running"))
        elif cmd == "refuse" and len(parts) == 2:
            FakeRobot.refuse = parts[1].lower() == "on"
            log("the robot %s teleoperation mode" % ("refuses" if FakeRobot.refuse else "accepts"))
        elif cmd == "x" and len(parts) == 2:
            FakeRobot.incremental = parts[1].lower() == "on"
            log("one arm per grip (incremental mode): %s" % ("on" if FakeRobot.incremental else "off"))
        elif cmd == "head" and len(parts) == 2:
            FakeRobot.head_follows_calls = parts[1].lower() == "on"
            if not FakeRobot.head_follows_calls:
                FakeRobot.head_mode = "TA_HEAD_CONTROL_MODE_MOCAP_RETARGET"
            log("head mode %s" % ("sticks" if FakeRobot.head_follows_calls else "does not stick"))
        elif cmd == "move" and len(parts) == 2:
            with dev.lock:
                dev.new_ip = parts[1]
        elif cmd == "status":
            log("address %s | page %s | word %s | bridge %s | robot state %s | vanished %s | stalled %s | refuse %s"
                " | head tilt %d deg | body %s | incremental %s | head mode %s | to headset %s" % (
                    dev.ip, "open" if gate.page_open() else "closed", svc.word, svc.bridge_mode, FakeRobot.state,
                    dev.vanished, dev.stalled, FakeRobot.refuse, svc.head_tilt_deg, svc.settings["teleop"]["body"],
                    FakeRobot.incremental, FakeRobot.head_mode, bin(svc.headset_state())))
        elif cmd in ("quit", "exit"):
            stop()
            return
        else:
            print(help_text, flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--ip", default="0.0.0.0", help="address to listen on (default: all addresses)")
    ap.add_argument("--web-port", type=int, default=8090)
    ap.add_argument("--data-port", type=int, default=39500)
    ap.add_argument("--discovery-port", type=int, default=discovery.DEFAULT_DISCOVERY_PORT)
    ap.add_argument("--session-port", type=int, default=sess.DEFAULT_PORT)
    a = ap.parse_args(argv)
    for p in (a.web_port, a.data_port, a.discovery_port, a.session_port):
        if p in FORBIDDEN_PORTS:
            ap.error("port %d belongs to the robot's own teleop stack" % p)

    tmp = tempfile.TemporaryDirectory(prefix="dev_robot_")
    robot = ThreadingHTTPServer(("127.0.0.1", 0), FakeRobot)          # the stand-in robot services
    threading.Thread(target=robot.serve_forever, daemon=True).start()
    url = "http://127.0.0.1:%d" % robot.server_address[1]
    sink = free_loopback_udp_port()                                   # "live" mode writes only here
    args = ts.build_parser().parse_args([
        "--listen-ip", a.ip, "--port", str(a.web_port), "--settings", os.path.join(tmp.name, "settings.json"),
        "--run-dir", os.path.join(tmp.name, "run"), "--sm-url", url, "--skillpilot-url", url, "--ta-url", url,
        "--robot-input-host", "127.0.0.1", "--robot-input-port", str(sink), "--poll-s", "0.5",
        "--bridge-arg=--no-discovery", "--session-port", str(a.session_port)])
    # Last line of defence: every robot-facing address must be this PC.
    for name in ("sm_url", "skillpilot_url", "ta_url"):
        if not getattr(args, name).startswith("http://127.0.0.1:"):
            raise SystemExit("refusing to start: %s is not on this PC" % name)
    if args.robot_input_host != "127.0.0.1" or args.robot_input_port in FORBIDDEN_PORTS:
        raise SystemExit("refusing to start: robot input is not a private loopback port")
    fake = os.path.join(tmp.name, "fake_recorder.py")
    with open(fake, "w") as fh:
        fh.write("import os, signal, sys, time\nos.makedirs(sys.argv[1])\nstop = []\n"
                 "signal.signal(signal.SIGINT, lambda *a: stop.append(1))\n"
                 "fh = open(os.path.join(sys.argv[1], 'bag_0.mcap'), 'wb')\n"
                 "while not stop:\n    fh.write(b'x' * 1000); fh.flush(); time.sleep(0.01)\n")
    args.recorder_cmd = lambda out, topics: [sys.executable, fake, out] + topics
    args.probe_cmd = None                                             # no ROS here
    dev = DevState()
    dev.ip = a.ip
    svc = ts.Service(args)
    ts.Handler.svc = svc
    gate = DevGate(svc, args, dev)
    disco = DevDiscovery(svc, dev, a.discovery_port, a.data_port)
    disco.start()
    svc.start_bridge("test")
    log("DEV robot up. Search answers on UDP %d, headset hellos on UDP %d, control page on port %d, data on UDP %d."
        % (disco.port, gate.session_port, a.web_port, a.data_port))
    log("Nothing here can reach a real robot.")

    def stop():
        gate.stop()

    signal.signal(signal.SIGINT, lambda *_: stop())
    signal.signal(signal.SIGTERM, lambda *_: stop())
    if sys.stdin.isatty() or not sys.stdin.closed:
        threading.Thread(target=console, args=(dev, svc, gate, stop), daemon=True).start()
    try:
        gate.run()
    finally:
        disco.stop = True
        svc.shutdown()
        robot.shutdown()
        tmp.cleanup()
        log("stopped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
