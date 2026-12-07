"""The DEV stand-in robot (tools/dev_robot.py): identity, silence, and following a headset
that keeps its session id and word but comes from a new address. Loopback only."""
import importlib.util
import os
import socket
import tempfile
import threading
import time
import unittest
from http.server import ThreadingHTTPServer

from robot import discovery, session
from robot import teleop_service as ts
from tests.test_service import FakeRobot
from tests.util import ROOT, free_udp_port

spec = importlib.util.spec_from_file_location("dev_robot", os.path.join(ROOT, "tools", "dev_robot.py"))
dev_robot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dev_robot)


def probe(port, host="127.0.0.1"):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.6)
    n = os.urandom(8)
    try:
        s.sendto(discovery.encode_probe(n), (host, port))
        return discovery.decode_reply(s.recvfrom(2048)[0], n)
    except socket.timeout:
        return None
    finally:
        s.close()


class TestDevRobot(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        robot = ThreadingHTTPServer(("127.0.0.1", 0), FakeRobot)
        threading.Thread(target=robot.serve_forever, daemon=True).start()
        cls.robot = robot
        url = "http://127.0.0.1:%d" % robot.server_address[1]
        args = ts.build_parser().parse_args([
            "--listen-ip", "127.0.0.1", "--port", "0", "--settings", os.path.join(cls.tmp.name, "s.json"),
            "--run-dir", os.path.join(cls.tmp.name, "run"), "--sm-url", url, "--skillpilot-url", url, "--ta-url", url,
            "--robot-input-port", str(free_udp_port(39400)), "--poll-s", "0.1", "--bridge-arg=--no-discovery",
            "--session-port", "0", "--no-standby"])
        args.probe_cmd = None
        cls.dev = dev_robot.DevState()
        cls.svc = ts.Service(args)
        ts.Handler.svc = cls.svc
        cls.gate = dev_robot.DevGate(cls.svc, args, cls.dev)
        cls.disco = dev_robot.DevDiscovery(cls.svc, cls.dev, 0, 39500)
        cls.disco.start()
        cls.t = threading.Thread(target=cls.gate.run, daemon=True)
        cls.t.start()
        cls.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    @classmethod
    def tearDownClass(cls):
        cls.disco.stop = True
        cls.svc.shutdown()
        cls.gate.stop()
        cls.t.join(timeout=5)
        cls.udp.close()
        cls.robot.shutdown()
        cls.tmp.cleanup()

    def hello(self, sid, word, src_ip="127.0.0.1"):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind((src_ip, 0))
        s.sendto(session.pack(session.HELLO, sid, word), ("127.0.0.1", self.gate.session_port))
        s.close()

    def test_options_set_tilt_and_arms_only_only_for_the_connected_headset(self):
        time.sleep(5.5)                                       # an earlier test's headset must have gone quiet
        self.hello(1234, "ROCK", src_ip="127.0.0.4")
        time.sleep(0.8)
        self.assertEqual(self.svc.word, "ROCK")
        c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        c.bind(("127.0.0.4", 0))
        c.sendto(session.pack_options(1234, "ROCK", 25, True), ("127.0.0.1", self.gate.session_port))
        c.sendto(session.pack_options(1234, "WOLF", -10, False), ("127.0.0.1", self.gate.session_port))   # wrong word
        time.sleep(0.8)
        c.close()
        self.assertEqual(self.svc.head_tilt_deg, 25)
        self.assertEqual(self.svc.settings["teleop"]["body"], "arms_only")

    def test_answers_as_dev(self):
        info = probe(self.disco.port)
        self.assertEqual((info["model"], info["robot_id"], info["mode"]), ("DEV", "dev0", "dry-run"))

    def test_vanish_and_appear(self):
        self.dev.vanished = True
        self.assertIsNone(probe(self.disco.port))
        self.dev.vanished = False
        self.assertIsNotNone(probe(self.disco.port))

    def test_follows_headset_to_new_address_and_keeps_page_unlocked(self):
        self.hello(777, "LAMP")
        time.sleep(0.8)
        self.assertEqual(self.svc.word, "LAMP")
        token = self.svc.token
        self.hello(777, "LAMP", src_ip="127.0.0.2")          # the headset's address changed
        time.sleep(0.8)
        self.assertEqual(self.gate.peer, ("127.0.0.2", 777))
        self.assertEqual(self.svc.token, token)               # page not re-keyed: browser stays unlocked
        self.assertEqual(self.svc.word, "LAMP")

    def test_new_session_with_new_word_does_relock(self):
        self.hello(900, "BOAT", src_ip="127.0.0.2")
        time.sleep(5.5)
        self.hello(901, "FERN", src_ip="127.0.0.3")
        time.sleep(0.8)
        self.assertEqual(self.svc.word, "FERN")

    def test_fixed_to_loopback(self):
        self.assertTrue(self.svc.a.sm_url.startswith("http://127.0.0.1:"))
        self.assertTrue(self.svc.a.ta_url.startswith("http://127.0.0.1:"))


if __name__ == "__main__":
    unittest.main()
