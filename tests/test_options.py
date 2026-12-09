import unittest

from robot import session as sess
from robot import teleop_service as ts


class OptionsDatagram(unittest.TestCase):
    def test_round_trip_and_range(self):
        for tilt in (-30, 0, 15, 60):
            for arms in (False, True):
                data = sess.pack_options(7, "ABCD", tilt, arms)
                kind, sid, word, arg = sess.unpack_ex(data)
                self.assertEqual((kind, sid, word), (sess.OPTIONS, 7, "ABCD"))
                self.assertEqual(sess.parse_options(arg), (tilt, arms))
        with self.assertRaises(ValueError):
            sess.pack_options(7, "ABCD", 61, False)
        with self.assertRaises(ValueError):
            sess.pack_options(7, "ABCD", -31, False)

    def test_bad_arguments_are_dropped(self):
        for arg in (0, 10, 200, 0x0200 | 70):
            with self.assertRaises(ValueError):
                sess.unpack_ex(sess.pack(sess.OPTIONS, 1, "ABCD", arg))

    def test_old_hello_rules_unchanged(self):
        self.assertEqual(sess.unpack_ex(sess.pack(sess.HELLO, 1, "ABCD", sess.HEAD_LOCKED))[3], sess.HEAD_LOCKED)
        with self.assertRaises(ValueError):
            sess.unpack_ex(sess.pack(sess.HELLO, 1, "ABCD", 70))


class _Svc:
    """Just the part of Service that set_options uses."""
    set_options = ts.Service.set_options

    def __init__(self, body="trackers"):
        self.head_tilt_deg, self._head_tried, self._tilt_dirty = 0, 5.0, False
        self._headset_arms_only = None
        self.settings = {"teleop": {"body": body}}
        self.saved = []
        self.live = False

    def bridge_running(self):
        return self.live

    bridge_mode = "live"

    def save_settings(self, new):
        self.saved.append(new)
        self.settings["teleop"]["body"] = new["teleop"]["body"]


def _wait_saved(s, n):
    import time
    for _ in range(100):
        if len(s.saved) >= n:
            return
        time.sleep(0.01)


class ServiceOptions(unittest.TestCase):
    def test_tilt_change_marks_dirty_once(self):
        s = _Svc()
        s.set_options(20, False)
        self.assertEqual((s.head_tilt_deg, s._tilt_dirty, s._head_tried), (20, True, 0.0))
        s._tilt_dirty = False
        s.set_options(20, False)
        self.assertFalse(s._tilt_dirty)

    def test_arms_only_follows_the_headset_choice(self):
        s = _Svc("trackers")
        s.set_options(0, True, session=1)
        _wait_saved(s, 1)
        self.assertEqual(s.saved, [{"teleop": {"body": "arms_only"}}])
        s.set_options(0, True, session=1)
        self.assertEqual(len(s.saved), 1)

    def test_new_headset_session_reasserts_its_choice(self):
        s = _Svc("trackers")
        s.set_options(0, True, session=1)
        _wait_saved(s, 1)
        s.settings["teleop"]["body"] = "trackers"   # changed on the control page meanwhile
        s.set_options(0, True, session=1)           # same session: left alone
        self.assertEqual(len(s.saved), 1)
        s.set_options(0, True, session=2)           # the headset connected again: its choice counts
        _wait_saved(s, 2)
        self.assertEqual(s.settings["teleop"]["body"], "arms_only")

    def test_never_switched_while_live(self):
        s = _Svc("trackers")
        s.live = True
        s.set_options(0, True, session=1)
        self.assertEqual(s.saved, [])
        s.live = False                              # left live mode: taken up with the next datagram
        s.set_options(0, True, session=1)
        _wait_saved(s, 1)
        self.assertEqual(s.settings["teleop"]["body"], "arms_only")

    def test_control_page_change_is_not_undone(self):
        s = _Svc("trackers")
        s.set_options(0, False, session=1)          # first options: the headset says trackers, already so
        s.settings["teleop"]["body"] = "arms_only"  # the operator switches it on the control page
        s.set_options(0, False, session=1)
        self.assertEqual(s.saved, [])
        self.assertEqual(s.settings["teleop"]["body"], "arms_only")


if __name__ == "__main__":
    unittest.main()


class _HeadSvc:
    """Just the part of Service that _housekeeping uses for the head mode."""
    _housekeeping = ts.Service._housekeeping

    def __init__(self):
        self.head_wanted, self.head_tilt_deg, self._tilt_dirty = sess.HEAD_LOCKED, 10, True
        self._head_tried, self._head_retries, self._head_reported, self.head_note = 0.0, 0, None, ""
        self.settings = {"data_collection": {"server_url": "", "enabled": False}}
        self.word = None
        self.calls = []

    def _ta_call(self, method, body):
        self.calls.append(body)
        return ""


class HeadModeRetries(unittest.TestCase):
    def run_for(self, s, reported, seconds, step=1.0, start=1000.0):
        from unittest import mock
        t = start
        while t < start + seconds:
            with mock.patch.object(ts.time, "time", return_value=t):
                s._housekeeping({}, {"head_control_mode": reported})
            t += step
        return t

    def test_robot_that_keeps_another_mode_is_asked_less_often(self):
        s = _HeadSvc()
        self.run_for(s, "TA_HEAD_CONTROL_MODE_MOCAP_RETARGET", 120)
        # 3 tries 4 s apart, then one every 30 s: about 6 in two minutes instead of 30
        self.assertLessEqual(len(s.calls), 7)
        self.assertGreaterEqual(len(s.calls), 5)
        self.assertAlmostEqual(s.calls[0]["pitch_rad"], 0.1745, places=3)

    def test_mode_that_sticks_is_not_sent_again(self):
        s = _HeadSvc()
        self.run_for(s, "TA_HEAD_CONTROL_MODE_STATIC_JOINT_ANGLES", 60)
        self.assertEqual(len(s.calls), 1)                   # once, for the tilt
        self.assertFalse(s._tilt_dirty)

    def test_short_mode_name_counts_as_the_same(self):
        s = _HeadSvc()
        self.run_for(s, "STATIC_JOINT_ANGLES", 60)
        self.assertEqual(len(s.calls), 1)

    def test_new_tilt_is_sent_at_once_even_after_backing_off(self):
        s = _HeadSvc()
        t = self.run_for(s, "TA_HEAD_CONTROL_MODE_MOCAP_RETARGET", 60)
        n = len(s.calls)
        s.set_options = ts.Service.set_options.__get__(s)
        s._headset_arms_only = (None, False)
        s.settings["teleop"] = {"body": "trackers"}
        s.set_options(20, False)
        self.run_for(s, "TA_HEAD_CONTROL_MODE_MOCAP_RETARGET", 1, start=t)
        self.assertEqual(len(s.calls), n + 1)
        self.assertAlmostEqual(s.calls[-1]["pitch_rad"], 0.349, places=3)


STATE_HEX = "4e54433101057300785634124c414d505c4544c2"


class StateDatagram(unittest.TestCase):
    def test_round_trip_and_checks(self):
        bits = sess.STATE_TELEOP | sess.STATE_INCR_KNOWN | sess.STATE_HEAD_KNOWN | sess.STATE_HEAD_OK
        d = sess.pack_state(0x12345678, "LAMP", bits)
        self.assertEqual(sess.unpack_state(d), (0x12345678, "LAMP", bits))
        with self.assertRaises(ValueError):
            sess.unpack_ex(d)                       # the robot's own gate never takes it as a headset datagram
        with self.assertRaises(ValueError):
            sess.pack_state(1, "LAMP", 1 << 10)
        bad = bytearray(d)
        bad[7] ^= 1
        with self.assertRaises(ValueError):
            sess.unpack_state(bytes(bad))

    def test_known_bytes_for_the_headset_cross_check(self):
        d = sess.pack_state(0x12345678, "LAMP", sess.STATE_UNLOCKED | sess.STATE_TELEOP | sess.STATE_CALIB_KNOWN
                            | sess.STATE_CALIBRATED | sess.STATE_INCR_KNOWN)
        self.assertEqual(d.hex(), STATE_HEX)


class HeadsetState(unittest.TestCase):
    def svc(self, robot_state, ta, live=False, unlocked=True, frames=True, head_ok=None):
        import threading
        s = ts.Service.__new__(ts.Service)
        s.lock = threading.Lock()
        s.cache = {"robot": {"state": robot_state}}
        s.ta, s.page_unlocked, s.head_ok, s.bridge_mode = ta, unlocked, head_ok, "live" if live else "test"
        s.bridge_running = lambda: True
        s.stream_active = lambda: frames
        return s

    def test_outside_teleop_mode_nothing_is_known_about_the_teleop_program(self):
        b = self.svc("Manual", {}).headset_state()
        self.assertEqual(b, sess.STATE_UNLOCKED | sess.STATE_FRAMES)

    def test_in_teleop_mode(self):
        b = self.svc(ts.TELEOP_STATE, {"mocap_calibrated": True, "incremental_mode_active": False},
                     live=True, head_ok=False).headset_state()
        self.assertTrue(b & sess.STATE_TELEOP and b & sess.STATE_LIVE)
        self.assertTrue(b & sess.STATE_CALIB_KNOWN and b & sess.STATE_CALIBRATED)
        self.assertTrue(b & sess.STATE_INCR_KNOWN)
        self.assertFalse(b & sess.STATE_INCREMENTAL)
        self.assertTrue(b & sess.STATE_HEAD_KNOWN)
        self.assertFalse(b & sess.STATE_HEAD_OK)
