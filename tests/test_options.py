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
