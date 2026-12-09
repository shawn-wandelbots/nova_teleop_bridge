#!/usr/bin/env python3
"""Nova Teleop control page, hosted on the robot.

    python3 robot/teleop_service.py

The page is NOT reachable all the time.  It opens when the headset app connects (the app
sends a small "hello" with a random four-letter word, see robot/session.py) and it closes
when the app says goodbye or after 15 minutes without anyone using the page.  The browser
has to type the word shown in the headset before it gets anything but the lock screen.

While it runs, the service also keeps the teleop bridge in test mode, so the headset app can
find the robot and its stream can be checked.  Test mode sends nothing to the robot.

What the page does:
  * shows the robot's state, its three boards, the robot's teleop input and the headset link
  * switches the robot into and out of its teleoperation state (the same two calls the
    vendor phone app makes)
  * starts and stops the teleop bridge (robot/teleop_bridge.py), in test mode or live
  * records episodes (camera video and robot data) and hands them to a server
    (robot/data_collection.py)

Nothing here moves the robot by itself: every action is a button press on the page.
Stdlib only.  The four-letter word keeps casual visitors out; it is not strong security,
and traffic is not encrypted: run it only on a network you trust.
"""
from __future__ import annotations

import argparse
import hmac
import json
import math
import os
import re
import secrets
import select
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from robot import session as sess  # noqa: E402
from robot import data_collection as dc  # noqa: E402

WEB_DIR = os.path.join(ROOT, "web")
BRIDGE = os.path.join(ROOT, "robot", "teleop_bridge.py")
TELEOP_STATE = "RemoteMotionStream"
COOKIE = "nova_teleop"

BOARDS = (("head", "Head board", "10.42.10.10"), ("main", "Main controller", "10.42.10.12"),
          ("compute", "Compute board", "10.42.10.11"))

DEFAULT_SETTINGS = {
    "bridge": {"sender_ip": "", "port": 39500},
    # What the robot does when the operator closes the connection in the headset.
    "session": {"leave_teleop_on_disconnect": True},
    # none | left | right: that arm does not follow the operator (its grip is passed on as released).
    # body: "trackers" = body tracking with motion trackers; "arms_only" = head and controllers
    # only, the rest of the body is sent as standing still (for the robot's incremental mode).
    "teleop": {"freeze_arm": "none", "body": "trackers"},
    "data_collection": {
        "enabled": False,
        "require_ready": True,               # refuse to start recording unless every check passes
        "task": "",
        "operator": "",
        "server_url": "",
        "server_token": "",
        # The robot always uploads the raw recording; conversion to LeRobot happens on the server.
        "upload_format": "raw",              # raw | lerobot (lerobot is not built yet)
        "keep_local_copy": False,
        "spool_dir": "/agibot/data/nova_teleop/spool",
        "max_spool_gb": 10,
        "min_free_gb": 3,
        # armpit_right is off by default: its key frames are too large to reach the head
        # computer intact, so its recorded video cannot be decoded (see README).
        "cameras": {"chest": True, "waist": True, "armpit_right": False,
                    "wrist_left": False, "wrist_right": False},
        # Keys that work while the control page has the keyboard focus (for a foot pedal).
        "hotkeys": {"start": "F8", "stop": "F9", "discard": "F10"},
    },
}
UPLOAD_FORMATS = ("lerobot", "raw")
HOTKEY_RE = re.compile(r"^((Ctrl|Alt|Shift|Meta)\+){0,4}[A-Za-z0-9]{1,20}$")   # e.g. F8, Ctrl+Alt+KeyR


def log(msg):
    print("[service %s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


def _same_kind(a, b):
    if isinstance(a, bool) or isinstance(b, bool):
        return isinstance(a, bool) and isinstance(b, bool)
    if isinstance(a, (int, float)):
        return isinstance(b, (int, float))
    return isinstance(a, str) and isinstance(b, str)


def merge_settings(base, new):
    """Copy of ``base``, taking values from ``new`` only for known keys of the same kind."""
    out = {}
    for k, v in base.items():
        n = new.get(k) if isinstance(new, dict) else None
        if isinstance(v, dict):
            out[k] = merge_settings(v, n)
        else:
            out[k] = n if n is not None and _same_kind(v, n) else v
    return out


def validate_settings(s):
    d = s["data_collection"]
    if d["upload_format"] not in UPLOAD_FORMATS:
        raise ValueError("upload format must be one of %s" % (UPLOAD_FORMATS,))
    if d["server_url"] and not d["server_url"].startswith(("http://", "https://")):
        raise ValueError("server address must start with http:// or https://")
    if not 1 <= d["max_spool_gb"] <= 2000:
        raise ValueError("temporary storage limit must be 1..2000 GB")
    port = s["bridge"]["port"]
    if not 1024 <= port <= 65535 or port in (25618, 25619, 15000, 51000):
        raise ValueError("bridge port must be 1024..65535 and not one of the robot's own teleop ports")
    ip = s["bridge"]["sender_ip"]
    if ip:
        try:
            socket.inet_aton(ip)
        except OSError:
            raise ValueError("headset address is not a valid IPv4 address")
    if not 1 <= d["min_free_gb"] <= 500:
        raise ValueError("free space to keep must be 1..500 GB")
    if s["teleop"]["freeze_arm"] not in ("none", "left", "right"):
        raise ValueError("freeze arm must be none, left or right")
    if s["teleop"]["body"] not in ("trackers", "arms_only"):
        raise ValueError("body must be trackers or arms_only")
    keys = [d["hotkeys"][k] for k in ("start", "stop", "discard")]
    for k in keys:
        if k and not HOTKEY_RE.match(k):
            raise ValueError("%r is not a usable key" % k)
    used = [k for k in keys if k]
    if len(set(used)) != len(used):
        raise ValueError("each hotkey must be a different key")
    if len(d["task"]) > 200 or len(d["operator"]) > 100:
        raise ValueError("task or operator name is too long")
    return s


TA_STATUS_KEYS = ("lifecycle_state", "active_preset", "mocap_calibrated", "mocap_running", "work_state",
                  "control_mode", "upper_body_mode", "head_control_mode", "incremental_mode_active",
                  "custom_homing_active", "collect_reset_active", "emergency_stopped", "input_hz",
                  "whole_body_reset_state", "last_action_result")
HEAD_MODES = {sess.HEAD_OPERATOR: "TA_HEAD_CONTROL_MODE_MOCAP_RETARGET",
              sess.HEAD_HANDS: "TA_HEAD_CONTROL_MODE_FOLLOW_HAND",
              sess.HEAD_LOCKED: "TA_HEAD_CONTROL_MODE_STATIC_JOINT_ANGLES"}


class NotReady(RuntimeError):
    def __init__(self, items):
        super().__init__("Not ready to record: " + "; ".join(i["label"] for i in items))
        self.items = items


class Service:
    def __init__(self, args):
        self.a = args
        self.lock = threading.Lock()
        self.settings_path = os.path.expanduser(args.settings)
        self.settings = self._load_settings()
        self.status_file = os.path.join(args.run_dir, "bridge_status.json")
        self.bridge_log = os.path.join(args.run_dir, "bridge.log")
        os.makedirs(args.run_dir, exist_ok=True)
        self.closing = False
        self.bridge = None            # subprocess.Popen
        self.bridge_mode = None
        self.transition = None        # {"action", "since", "error"}
        self.last_error = ""
        self.cache = {"robot": {"reachable": False}, "boards": {}, "input": {}}
        # ---- page access (see Gate) ----
        self.word = None              # four letters from the headset; None = page closed
        self.token = None             # cookie value of the unlocked browser(s)
        self.last_interaction = 0.0
        self.bad_tries = 0
        self.locked_until = 0.0
        rec_cfg = dc.load_recording_config(args.recording_config)
        self.data = dc.DataCollection(lambda: self.settings["data_collection"], rec_cfg,
                                      build_cmd=getattr(args, "recorder_cmd", None), context=self._episode_context,
                                      probe_cmd=getattr(args, "probe_cmd", dc.ros_probe_command(rec_cfg)),
                                      run_dir=args.run_dir)
        self.ta = {}                  # what the robot's teleop program reports (only in teleop mode)
        self.head_wanted = sess.HEAD_UNSET      # chosen in the headset app
        self.head_note = ""
        self.head_tilt_deg = 0                  # chosen in the headset app, used in the locked head mode
        self._tilt_dirty = False
        self._headset_arms_only = None
        self._head_tried = 0.0
        self._head_retries = 0                  # head mode calls in a row that did not stick
        self._head_reported = None              # last head mode the robot reported (logged on change)
        self.head_ok = None                     # None: not known; else the robot reports the chosen mode
        self.page_unlocked = False
        self.home = {"t": 0.0, "result": "", "counter": None}
        self.server_health = {"t": 0.0, "ok": None, "detail": ""}
        threading.Thread(target=self._poll_loop, daemon=True).start()

    # ---- page access ------------------------------------------------------------------------
    def open_page(self, word):
        with self.lock:
            self.word, self.token = word, secrets.token_urlsafe(24)
            self.page_unlocked = False
            self.last_interaction = time.time()
            self.bad_tries, self.locked_until = 0, 0.0

    def close_page(self):
        with self.lock:
            self.word = self.token = None
            self.page_unlocked = False

    def touch(self):
        self.last_interaction = time.time()

    def stream_active(self):
        """True while valid headset frames are arriving (the operator is teleoperating)."""
        try:
            with open(self.status_file) as fh:
                snap = json.load(fh)
            return time.time() - snap.get("t", 0) < 3.0 and snap.get("valid_hz", 0) > 0
        except (OSError, ValueError):
            return False

    def headset_left(self):
        """The operator closed the connection in the headset: stop feeding the robot and,
        if set so, take the robot out of teleoperation mode."""
        self.data.stop_if_recording("the headset connection was closed")
        if self.bridge_running() and self.bridge_mode == "live":
            self.stop_bridge()
        with self.lock:
            leave = self.settings["session"]["leave_teleop_on_disconnect"]
            in_teleop = self.cache["robot"].get("state") == TELEOP_STATE
        if leave and in_teleop:
            try:
                self.teleop("stop")
            except RuntimeError as e:
                log("could not leave teleoperation mode: %s" % e)

    def headset_state(self):
        """State bits for the headset (NTC1 kind 5): what the operator cannot see from the headset."""
        with self.lock:
            robot, ta = dict(self.cache["robot"]), dict(self.ta)
            bits = sess.STATE_UNLOCKED if self.page_unlocked else 0
        if robot.get("state") == TELEOP_STATE:
            bits |= sess.STATE_TELEOP
        if self.bridge_running() and self.bridge_mode == "live":
            bits |= sess.STATE_LIVE
        if self.stream_active():
            bits |= sess.STATE_FRAMES
        if "mocap_calibrated" in ta:
            bits |= sess.STATE_CALIB_KNOWN | (sess.STATE_CALIBRATED if ta["mocap_calibrated"] else 0)
        if "incremental_mode_active" in ta:
            bits |= sess.STATE_INCR_KNOWN | (sess.STATE_INCREMENTAL if ta["incremental_mode_active"] else 0)
        if self.head_ok is not None and ta:
            bits |= sess.STATE_HEAD_KNOWN | (sess.STATE_HEAD_OK if self.head_ok else 0)
        return bits

    def idle_seconds(self):
        return time.time() - self.last_interaction

    def unlock(self, word):
        """Returns the cookie token, or raises PermissionError with a message for the page."""
        now = time.time()
        with self.lock:
            if self.word is None:
                raise PermissionError("the page is closed")
            if now < self.locked_until:
                raise PermissionError("too many wrong tries: wait %d s" % (self.locked_until - now + 1))
            ok = hmac.compare_digest(str(word).strip().upper().encode(), self.word.encode())
            if not ok:
                self.bad_tries += 1
                if self.bad_tries >= self.a.max_tries:
                    self.bad_tries, self.locked_until = 0, now + self.a.lockout_s
                raise PermissionError("that is not the word shown in the headset")
            self.bad_tries = 0
            self.last_interaction = now
            self.page_unlocked = True
            return self.token

    def authorised(self, cookie_header):
        token = self.token
        if not token or not cookie_header:
            return False
        for part in cookie_header.split(";"):
            k, _, v = part.strip().partition("=")
            if k == COOKIE and hmac.compare_digest(v.encode(), token.encode()):
                return True
        return False

    # ---- settings -----------------------------------------------------------------------
    def _load_settings(self):
        try:
            with open(self.settings_path) as fh:
                return validate_settings(merge_settings(DEFAULT_SETTINGS, json.load(fh)))
        except (OSError, ValueError):
            return merge_settings(DEFAULT_SETTINGS, {})

    def save_settings(self, new):
        s = validate_settings(merge_settings(self.settings, new))
        os.makedirs(os.path.dirname(self.settings_path), exist_ok=True)
        tmp = self.settings_path + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(s, fh, indent=2)
        os.replace(tmp, self.settings_path)
        with self.lock:
            changed = s["teleop"]["body"] != self.settings["teleop"]["body"]
            self.settings = s
        if changed and self.bridge_running() and self.bridge_mode == "test":
            self._kill_bridge()                     # the test-mode link picks the new choice up at once
            try:
                self.start_bridge("test")
            except (RuntimeError, OSError) as e:
                log("could not restart the bridge: %s" % e)
        return s

    # ---- robot calls ----------------------------------------------------------------------
    def _rpc(self, base, method, timeout, body=None):
        req = urllib.request.Request(base.rstrip("/") + "/rpc/" + method, data=json.dumps(body or {}).encode(),
                                     headers={"content-type": "application/json"}, method="POST")
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode() or "{}")

    def _poll_loop(self):
        while True:
            robot = {"reachable": False, "state": "", "status": ""}
            try:
                r = self._rpc(self.a.sm_url, "aimdk.protocol.SystemService/GetSystemState", 2.0)
                robot = {"reachable": True, "state": r.get("cur_state", ""),
                         "status": r.get("cur_status", "").replace("SystemStatus_", "")}
            except (OSError, ValueError):
                pass
            boards = {}
            for key, _, ip in BOARDS:
                boards[key] = self._tcp_open(ip, 22)
            inp = {"running": self._process_running("hal_remote"),
                   "controller_running": self._process_running("teleop_avatar")}
            ta = {}
            if robot.get("state") == TELEOP_STATE:
                try:
                    r = self._rpc(self.a.ta_url, "aimdk.protocol.TaService/GetServiceStatus", 1.5)
                    ta = {k: r[k] for k in TA_STATUS_KEYS if k in r}
                except (OSError, ValueError):
                    pass
            with self.lock:
                self.cache = {"robot": robot, "boards": boards, "input": inp}
                self.ta = ta
            try:
                self._housekeeping(robot, ta)
            except Exception as e:                  # the poller must never die
                log("housekeeping: %s" % e)
            time.sleep(self.a.poll_s)

    def _housekeeping(self, robot, ta):
        now = time.time()
        d = self.settings["data_collection"]
        # the head mode chosen in the headset is applied whenever the robot reports another one
        want = HEAD_MODES.get(self.head_wanted)
        locked = self.head_wanted == sess.HEAD_LOCKED
        reported = ta.get("head_control_mode") if ta else None
        if ta and reported != self._head_reported:
            self._head_reported = reported
            log("robot reports head control: %s" % reported)
        same = reported is not None and (reported == want or "TA_HEAD_CONTROL_MODE_%s" % reported == want)
        self.head_ok = same if (want and reported is not None) else None
        if not want or not ta or (same and not (locked and self._tilt_dirty)):
            self._head_retries = 0
        # Every 4 s at first; when the robot keeps reporting another mode, only every 30 s after 3 tries.
        wait = 4.0 if self._head_retries < 3 else 30.0
        if want and ta and (not same or (locked and self._tilt_dirty)) and now - self._head_tried > wait:
            self._head_tried = now
            self._head_retries += 1
            if self._head_retries == 4:
                log("head control: the robot keeps reporting %s instead of %s; trying again every 30 s"
                    % (reported, want))
            pitch = math.radians(self.head_tilt_deg) if locked else 0.0
            self.head_note = self._ta_call("SetHeadControlMode", {"mode": want, "yaw_rad": 0.0, "pitch_rad": pitch})
            if not self.head_note:
                self._tilt_dirty = False
            log("head control -> %s (pitch %.0f deg): %s" % (want, math.degrees(pitch), self.head_note or "ok"))
        if d["server_url"] and now - self.server_health["t"] > 10.0:
            try:
                h = self.data._request(d, "GET", "/api/health", timeout=3)
                self.server_health = {"t": now, "ok": True, "detail": "%s GB free" % h.get("free_gb", "?"),
                                      "root": h.get("root", "")}
            except (OSError, RuntimeError) as e:
                self.server_health = {"t": now, "ok": False, "detail": str(e)[:160]}
        if self.word and d["enabled"] and not self.data.recording():
            rep = self.data.streams_report()
            if rep["enabled"] and not rep["running"] and (rep["age_s"] is None or rep["age_s"] > 60.0):
                self.data.check_streams()

    def _ta_call(self, method, body=None):
        """Calls the robot's teleop program.  Returns "" or what went wrong."""
        try:
            r = self._rpc(self.a.ta_url, "aimdk.protocol.TaService/" + method, 5.0, body)
        except urllib.error.HTTPError as e:
            return "robot refused: %s" % (e.read().decode(errors="replace")[:200] or e.reason)
        except (OSError, ValueError) as e:
            return "no answer from the robot's teleop program: %s" % e
        h = r.get("header", {}) if isinstance(r, dict) else {}
        code = str(h.get("code", "0"))
        return "" if code in ("0", "") else (h.get("msg") or "robot answered with code " + code)

    def set_head_wanted(self, mode):
        if mode != sess.HEAD_UNSET and mode != self.head_wanted:
            self.head_wanted, self._head_tried, self._head_retries = mode, 0.0, 0
            log("headset asks for head control: %s" % HEAD_MODES.get(mode))

    def set_options(self, tilt_deg, arms_only, session=None):
        """The headset's options (kind 4), sent with every hello: act only on a change.

        The body source is taken from the headset once per headset session (and again if the
        headset's choice changes), so a change made on the control page is not undone every
        second.  It is never switched while the link is live: the running bridge would not
        follow, and the arms must not change source mid-motion.  It is then taken up later."""
        if tilt_deg != self.head_tilt_deg:
            self.head_tilt_deg, self._head_tried, self._tilt_dirty, self._head_retries = tilt_deg, 0.0, True, 0
            log("headset asks for head tilt %d deg" % tilt_deg)
        choice = (session, bool(arms_only))
        if choice == self._headset_arms_only:
            return
        want = "arms_only" if arms_only else "trackers"
        if want != self.settings["teleop"]["body"]:
            if self.bridge_running() and self.bridge_mode == "live":
                return                              # not now; asked again with the next options datagram
            log("headset asks for body source: %s" % want)

            def save():
                try:
                    self.save_settings({"teleop": {"body": want}})
                except (ValueError, OSError) as e:
                    log("could not change the body source: %s" % e)
            threading.Thread(target=save, daemon=True).start()   # may restart the test-mode bridge: not in the gate
        self._headset_arms_only = choice

    def return_to_start(self, counter):
        """The operator pressed 'return to start' in the headset.  Once per counter value."""
        if counter == self.home["counter"]:
            return
        self.home["counter"] = counter
        with self.lock:
            teleop = self.cache["robot"].get("state") == TELEOP_STATE
        if not teleop:
            self.home.update(t=time.time(), result="ignored: the robot is not in teleoperation mode")
        else:
            err = self._ta_call(self.a.home_call)
            self.home.update(t=time.time(), result=err or "ok")
        log("return to start (%s): %s" % (self.a.home_call, self.home["result"]))
        with self.lock:
            rec = self.data.rec
            if rec is not None:
                rec.setdefault("events", []).append({"t": time.time(), "event": "return_to_start",
                                                     "result": self.home["result"]})

    def readiness(self):
        """[{"label", "ok", "detail"}]: everything that should be true before recording starts."""
        with self.lock:
            robot, ta = dict(self.cache["robot"]), dict(self.ta)
        d = self.settings["data_collection"]
        b = self._bridge_status()
        link = b.get("link") or {}
        items = []

        def add(label, ok, detail=""):
            items.append({"label": label, "ok": bool(ok), "detail": detail})
        add("Robot is in teleoperation mode", robot.get("state") == TELEOP_STATE, "" if robot.get("reachable") else "robot does not answer")
        live = b.get("running") and b.get("mode") == "live"
        add("Headset link is live and healthy", live and link.get("state") == "active" and link.get("valid_hz", 0) >= 80,
            "test mode" if not live else "%s frames a second" % link.get("valid_hz", 0))
        if "mocap_calibrated" in ta:
            add("Operator is calibrated", ta["mocap_calibrated"], "press X + Y + A + B" if not ta["mocap_calibrated"] else "")
        rep = self.data.streams_report()
        if rep["enabled"]:
            if rep["error"]:
                add("Cameras and joint data are arriving", False, rep["error"])
            elif not rep["fresh"]:
                add("Cameras and joint data are arriving", False, "being checked, try again in a few seconds")
            else:
                bad = [i for i in rep["items"] if not i["ok"]]
                add("Cameras and joint data are arriving", not bad,
                    "; ".join("%s: %s" % (i["topic"], i["text"]) for i in bad)
                    or "%d streams checked %d s ago" % (len(rep["items"]), rep["age_s"]))
        if not d["server_url"]:
            add("Upload server answers", False, "no server address in Settings")
        else:
            add("Upload server answers", self.server_health["ok"], self.server_health["detail"])
        free = dc.free_bytes(self.data.spool()) / dc.GB
        add("Robot has free space", free >= d["min_free_gb"], "%.1f GB free" % free)
        add("Task and operator are filled in", d["task"].strip() and d["operator"].strip(), "see Settings")
        return items

    def start_recording(self, force=False):
        if self.settings["data_collection"]["require_ready"] and not force and not self.data.recording():
            bad = [i for i in self.readiness() if not i["ok"]]
            if bad:
                raise NotReady(bad)
        ep = self.data.start()
        with self.lock:
            rec = self.data.rec
            if rec is not None and force:
                rec.setdefault("events", []).append({"t": time.time(), "event": "started_without_ready_check"})
        return ep

    @staticmethod
    def _tcp_open(ip, port):
        try:
            with socket.create_connection((ip, port), timeout=0.6):
                return True
        except OSError:
            return False

    @staticmethod
    def _process_running(name):
        try:
            return subprocess.run(["pgrep", "-f", "/opt/agibot/bin/" + name], stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL, timeout=2).returncode == 0
        except (OSError, subprocess.SubprocessError):
            return False

    def teleop(self, action):
        """action: 'start' or 'stop'. The robot takes about 25 s to answer; runs in the background."""
        method = {"start": "StartRemoteMotionStream", "stop": "StopRemoteMotionStream"}[action]
        with self.lock:
            if self.transition and not self.transition.get("done"):
                raise RuntimeError("the robot is already changing state")
            self.transition = {"action": action, "since": time.time(), "done": False, "error": ""}

        def run():
            err = ""
            try:
                r = self._rpc(self.a.skillpilot_url, "aimdk.protocol.SkillPilotService/" + method, 60.0)
                h = r.get("header", {}) if isinstance(r, dict) else {}
                code = str(h.get("code", r.get("code", "0")))
                if code not in ("0", ""):
                    err = h.get("msg") or r.get("msg") or ("robot answered with code " + code)
            except urllib.error.HTTPError as e:
                err = "robot refused: %s" % (e.read().decode(errors="replace")[:300] or e.reason)
            except (OSError, ValueError) as e:
                err = "no answer from the robot: %s" % e
            with self.lock:
                if self.transition is not None:
                    self.transition.update(done=True, error=err, finished=time.time())
            log("teleop %s -> %s" % (action, err or "ok"))

        log("teleop %s requested" % action)
        threading.Thread(target=run, daemon=True).start()

    # ---- bridge process ---------------------------------------------------------------------
    def bridge_running(self):
        return self.bridge is not None and self.bridge.poll() is None

    def start_bridge(self, mode):
        if mode not in ("test", "live"):
            raise ValueError("mode must be 'test' or 'live'")
        if self.bridge_running():
            if self.bridge_mode == mode:
                raise RuntimeError("the headset link is already in %s mode" % mode)
            self._kill_bridge()
        with self.lock:
            b = self.settings["bridge"]
            cmd = [sys.executable, BRIDGE, "--port", str(b["port"]), "--status-file", self.status_file]
            if b["sender_ip"]:
                cmd += ["--sender-ip", b["sender_ip"]]
            if mode == "live":
                cmd += ["--robot-input", "--robot-input-host", self.a.robot_input_host,
                        "--robot-input-port", str(self.a.robot_input_port)]
            if self.settings["teleop"]["body"] == "arms_only":
                cmd += ["--arms-only"]
            if self.head_wanted == sess.HEAD_LOCKED:
                cmd += ["--hold-head"]          # taken up when the bridge (re)starts, e.g. at Go live
            if mode == "live" and self.settings["teleop"]["freeze_arm"] != "none":
                cmd += ["--freeze-arm", self.settings["teleop"]["freeze_arm"]]
            cmd += self.a.bridge_arg
            logfh = open(self.bridge_log, "ab")
            self.bridge = subprocess.Popen(cmd, stdout=logfh, stderr=subprocess.STDOUT, cwd=ROOT)
            logfh.close()
            self.bridge_mode = mode
        log("bridge started (%s), pid %d" % (mode, self.bridge.pid))

    def stop_bridge(self):
        """Leave live mode. With standby on, the bridge goes back to test mode (sends nothing)."""
        self._kill_bridge()
        if self.a.standby and not self.closing:
            try:
                self.start_bridge("test")
            except (RuntimeError, OSError) as e:
                log("could not restart the bridge in test mode: %s" % e)

    def shutdown(self):
        self.closing = True
        self.data.shutdown()
        self._kill_bridge()

    def _episode_context(self):
        """Stored in every episode: what the robot and the headset link were doing."""
        with self.lock:
            robot = dict(self.cache.get("robot", {}))
        ctx = {"robot": robot, "bridge_mode": self.bridge_mode if self.bridge_running() else None,
               "robot_teleop_program": dict(self.ta), "head_control_chosen_in_headset": HEAD_MODES.get(self.head_wanted),
               "freeze_arm": self.settings["teleop"]["freeze_arm"], "body_source": self.settings["teleop"]["body"]}
        try:
            with open(self.status_file) as fh:
                ctx["link"] = json.load(fh)
        except (OSError, ValueError):
            pass
        try:
            with open(os.path.join(ROOT, "config", "transform.json")) as fh:
                ctx["transform"] = json.load(fh)
        except (OSError, ValueError):
            pass
        return ctx

    def _kill_bridge(self):
        with self.lock:
            p = self.bridge
        if p is None or p.poll() is not None:
            return
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
        log("bridge stopped")

    def _bridge_status(self):
        running = self.bridge_running()
        out = {"running": running, "mode": self.bridge_mode if running else None, "managed": True}
        try:
            with open(self.status_file) as fh:
                snap = json.load(fh)
            if time.time() - snap.get("t", 0) < 5:
                out.update(link=snap)
                if not running:       # a bridge started by hand with the same status file
                    out.update(running=True, managed=False,
                               mode="live" if snap.get("mode") != "dry-run" else "test")
        except (OSError, ValueError):
            pass
        try:
            with open(self.bridge_log, "rb") as fh:
                fh.seek(0, os.SEEK_END)
                fh.seek(max(0, fh.tell() - 4000))
                out["log"] = fh.read().decode(errors="replace").splitlines()[-12:]
        except OSError:
            out["log"] = []
        return out

    def status(self):
        with self.lock:
            snap = dict(self.cache)
            tr = dict(self.transition) if self.transition else None
            settings = self.settings
        if tr and tr.get("done") and time.time() - tr.get("finished", 0) > 30 and not tr.get("error"):
            tr = None
        snap["boards"] = [{"key": k, "name": n, "up": bool(snap["boards"].get(k))} for k, n, _ in BOARDS]
        snap["robot"]["teleop"] = snap["robot"].get("state") == TELEOP_STATE
        snap["transition"] = tr
        snap["bridge"] = self._bridge_status()
        snap["settings"] = settings
        snap["data"] = self.data.status()
        snap["ready"] = self.readiness()
        snap["ta"] = dict(self.ta)
        snap["head"] = {"wanted": HEAD_MODES.get(self.head_wanted), "note": self.head_note}
        snap["home"] = {k: self.home[k] for k in ("t", "result")}
        snap["server"] = dict(self.server_health)
        snap["closes_in"] = max(0, int(self.a.idle_close_s - self.idle_seconds()))
        snap["time"] = time.time()
        return snap


class Handler(BaseHTTPRequestHandler):
    server_version = "NovaTeleop/1"
    svc: Service = None

    def log_message(self, fmt, *args):      # quiet: the poller would fill the log
        pass

    def _send(self, code, body, ctype="application/json", cookie=None):
        if not isinstance(body, bytes):
            body = json.dumps(body).encode()
        self.send_response(code)
        if cookie:
            self.send_header("Set-Cookie", "%s=%s; Path=/; HttpOnly; SameSite=Strict" % (COOKIE, cookie))
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path == "/api/status":
            if not self.svc.authorised(self.headers.get("Cookie")):
                return self._send(401, {"error": "locked"})
            return self._send(200, self.svc.status())
        if path == "/gestures.svg":
            try:
                with open(os.path.join(WEB_DIR, "gestures.svg"), "rb") as fh:
                    return self._send(200, fh.read(), "image/svg+xml")
            except OSError:
                return self._send(404, {"error": "not found"})
        if path in ("/", "/index.html"):
            try:
                with open(os.path.join(WEB_DIR, "index.html"), "rb") as fh:
                    return self._send(200, fh.read(), "text/html; charset=utf-8")
            except OSError:
                return self._send(500, {"error": "web/index.html is missing"})
        self._send(404, {"error": "not found"})

    def do_POST(self):
        # A plain cross-site form cannot set this header, so other web pages cannot press buttons here.
        if self.headers.get("X-Nova-Teleop") != "1":
            return self._send(403, {"error": "missing X-Nova-Teleop header"})
        try:
            n = int(self.headers.get("Content-Length") or 0)
            if n > 65536:
                return self._send(413, {"error": "too large"})
            body = json.loads(self.rfile.read(n).decode() or "{}") if n else {}
            if not isinstance(body, dict):
                raise ValueError("body must be a JSON object")
        except ValueError as e:
            return self._send(400, {"error": str(e)})
        path = self.path.split("?", 1)[0]
        if path == "/api/unlock":
            try:
                return self._send(200, {"ok": True}, cookie=self.svc.unlock(body.get("word", "")))
            except PermissionError as e:
                return self._send(403, {"error": str(e)})
        if not self.svc.authorised(self.headers.get("Cookie")):
            return self._send(401, {"error": "locked"})
        self.svc.touch()                    # any button press or page activity counts as use
        try:
            if path == "/api/ping":
                pass
            elif path == "/api/teleop/start":
                self.svc.teleop("start")
            elif path == "/api/teleop/stop":
                self.svc.stop_bridge()          # stop feeding the robot before it leaves teleop
                self.svc.teleop("stop")
            elif path == "/api/bridge/start":
                self.svc.start_bridge(body.get("mode", "test"))
            elif path == "/api/bridge/stop":
                self.svc.stop_bridge()
            elif path == "/api/record/start":
                try:
                    return self._send(200, {"ok": True, "episode": self.svc.start_recording(bool(body.get("force")))})
                except NotReady as e:
                    return self._send(409, {"error": str(e), "not_ready": e.items})
            elif path == "/api/streams/check":
                self.svc.data.check_streams()
            elif path == "/api/record/stop":
                return self._send(200, {"ok": True, "episode": self.svc.data.stop()})
            elif path == "/api/record/discard":
                return self._send(200, {"ok": True, "episode": self.svc.data.discard()})
            elif path == "/api/upload/retry":
                self.svc.data.retry_now()
            elif path == "/api/settings":
                return self._send(200, {"ok": True, "settings": self.svc.save_settings(body)})
            else:
                return self._send(404, {"error": "not found"})
        except (ValueError, RuntimeError) as e:
            return self._send(409, {"error": str(e)})
        except OSError as e:
            return self._send(500, {"error": str(e)})
        self._send(200, {"ok": True})


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--listen-ip", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--settings", default="~/.config/nova_teleop/settings.json")
    ap.add_argument("--run-dir", default=os.path.expanduser("~/.local/state/nova_teleop"),
                    help="bridge log and status snapshot live here")
    ap.add_argument("--sm-url", default="http://10.42.10.12:51011", help="robot state service")
    ap.add_argument("--skillpilot-url", default="http://10.42.10.12:52893", help="service that switches teleop on/off")
    ap.add_argument("--ta-url", default="http://127.0.0.1:56623", help="the robot's teleop program (TaService)")
    ap.add_argument("--home-call", default="EnterCustomHome",
                    help="TaService call made for 'return to start' from the headset (default %(default)s)")
    ap.add_argument("--robot-input-host", default="127.0.0.1")
    ap.add_argument("--robot-input-port", type=int, default=25618)
    ap.add_argument("--recording-config", default=os.path.join(ROOT, "config", "recording.json"),
                    help="what an episode records (default %(default)s)")
    ap.add_argument("--poll-s", type=float, default=2.0)
    ap.add_argument("--bridge-arg", action="append", default=[], help="extra argument for the bridge (repeatable)")
    ap.add_argument("--session-port", type=int, default=sess.DEFAULT_PORT,
                    help="UDP port for the headset's hello / goodbye (default %(default)s)")
    ap.add_argument("--idle-close-s", type=float, default=900.0, help="close the page after this long without use")
    ap.add_argument("--max-tries", type=int, default=5, help="wrong words before a pause")
    ap.add_argument("--lockout-s", type=float, default=30.0)
    ap.add_argument("--no-standby", dest="standby", action="store_false",
                    help="do not keep the bridge running in test mode")
    return ap


class Gate:
    """Opens the web page when a headset says hello and closes it again.

    hello (new session)  -> page opens with that word; browsers unlocked before are locked out
    goodbye              -> page closes; live link stops; robot leaves teleoperation mode (setting)
    idle_close_s unused  -> page closes.  Teleoperating counts as use: while valid headset
                            frames arrive the page never idles out.  A page closed for idleness
                            comes back, with the same word, as soon as that headset streams again.
    While a headset keeps saying hello, hellos from other addresses are ignored.
    """
    HELLO_FRESH_S = 5.0

    def __init__(self, svc, args):
        self.svc, self.a = svc, args
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind((args.listen_ip, args.session_port))
        self.udp.setblocking(False)
        self.session_port = self.udp.getsockname()[1]
        self.httpd = None
        self.web_port = None
        self.peer = None              # (ip, session id)
        self.ended = None             # the session whose page was closed: its late hellos do not reopen it
        self.resumable = False        # ended by idleness (not by goodbye): may come back
        self.ended_hello = 0.0
        self.last_hello = 0.0
        self._stop = False

    def page_open(self):
        return self.httpd is not None

    def _open(self, word, why):
        if self.httpd is None:
            self.httpd = ThreadingHTTPServer((self.a.listen_ip, self.a.port), Handler)
            self.httpd.daemon_threads = True
            self.web_port = self.httpd.server_address[1]
            threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.svc.open_page(word)
        log("page OPEN on port %d (%s)" % (self.web_port, why))

    def _close(self, why, resumable=False):
        if not resumable:
            self.svc.close_page()         # forget the word: a new connection is needed
        self.resumable = resumable
        self.ended, self.peer = self.peer or self.ended, None
        if self.httpd is not None:
            h, self.httpd = self.httpd, None
            h.shutdown()
            h.server_close()
            log("page CLOSED (%s)" % why)

    def _on_datagram(self, data, ip, now):
        try:
            kind, sid, word, arg = sess.unpack_ex(data)
        except ValueError:
            return
        only = self.svc.settings["bridge"]["sender_ip"]
        if only and ip != only:
            return
        if kind == sess.HELLO:
            if self.peer == (ip, sid):
                self.last_hello = now
                self.svc.set_head_wanted(arg & 0xFF)
                return
            if self.ended == (ip, sid):
                self.ended_hello = now              # closed for this connection; see step() for the way back
                return
            if self.peer and self.peer[0] != ip and now - self.last_hello < self.HELLO_FRESH_S:
                return                              # another headset is connected right now
            self.peer, self.last_hello = (ip, sid), now
            self.resumable = False
            self._open(word, "headset %s connected" % ip)
            self.svc.set_head_wanted(arg & 0xFF)
        elif kind == sess.OPTIONS:
            if self.peer == (ip, sid) and word == self.svc.word:
                self.svc.set_options(*sess.parse_options(arg), session=sid)
        elif kind == sess.COMMAND:
            if self.peer == (ip, sid) and word == self.svc.word and arg >> 8 == sess.CMD_RETURN_TO_START:
                threading.Thread(target=self.svc.return_to_start, args=(arg & 0xFF,), daemon=True).start()
        elif kind == sess.BYE and self.peer == (ip, sid):
            self._close("headset closed the connection")
            self.svc.headset_left()
        elif kind == sess.BYE and (self.peer is None or self.ended == (ip, sid)):
            if self.resumable and self.ended == (ip, sid):
                self.svc.close_page()
                self.svc.headset_left()
            self.ended, self.resumable = (ip, sid), False

    def step(self, timeout=0.5):
        try:
            readable, _, _ = select.select([self.udp], [], [], timeout)
        except InterruptedError:
            return
        now = time.monotonic()
        if readable:
            while True:
                try:
                    data, addr = self.udp.recvfrom(256)
                except (BlockingIOError, InterruptedError):
                    break
                self._on_datagram(data, addr[0], now)
                self._answer_hello(data, addr)
        active = self.svc.stream_active()
        if self.httpd is not None:
            if active:
                self.svc.touch()                    # teleoperating counts as using the page
            elif self.svc.idle_seconds() > self.a.idle_close_s:
                self._close("not used for %d min" % (self.a.idle_close_s // 60), resumable=True)
        elif self.resumable and active and self.ended and now - self.ended_hello < self.HELLO_FRESH_S:
            # the same headset is streaming again: give the page back, same word, same browsers
            self.peer, self.ended, self.resumable, self.last_hello = self.ended, None, False, now
            self.httpd = ThreadingHTTPServer((self.a.listen_ip, self.a.port), Handler)
            self.httpd.daemon_threads = True
            self.web_port = self.httpd.server_address[1]
            threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
            self.svc.touch()
            log("page OPEN again on port %d (headset is streaming again)" % self.web_port)

    def _answer_hello(self, data, addr):
        """A hello from the connected headset gets one state datagram back (NTC1 kind 5)."""
        if self.peer is None or addr[0] != self.peer[0]:
            return
        try:
            kind, sid, word, _ = sess.unpack_ex(data)
        except ValueError:
            return
        if kind != sess.HELLO or sid != self.peer[1] or word != self.svc.word:
            return
        try:
            self.udp.sendto(sess.pack_state(sid, word, self.svc.headset_state()), addr)
        except (OSError, ValueError) as e:
            log("state to the headset not sent: %s" % e)

    def run(self):
        while not self._stop:
            self.step()
        self._close("service stopping")
        self.udp.close()

    def stop(self):
        self._stop = True


def main(argv=None):
    a = build_parser().parse_args(argv)
    if a.session_port in (25618, 25619, 15000, 51000):
        raise SystemExit("that session port belongs to the robot's own teleop stack")
    svc = Service(a)
    Handler.svc = svc
    gate = Gate(svc, a)
    signal.signal(signal.SIGINT, lambda *_: gate.stop())
    signal.signal(signal.SIGTERM, lambda *_: gate.stop())
    log("waiting for a headset on UDP %d; the page (port %d) opens when one connects" % (gate.session_port, a.port))
    if a.standby:
        try:
            svc.start_bridge("test")
        except (RuntimeError, OSError) as e:
            log("could not start the bridge in test mode: %s" % e)
    try:
        gate.run()
    finally:
        svc.shutdown()          # never leave a bridge feeding the robot without its service
        log("stopped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
