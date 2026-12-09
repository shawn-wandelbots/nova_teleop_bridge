"""Arms-only mode: the body skeleton made from headset and controllers (no trackers)."""
import math
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tests"))
from robot import a3_proto as pb  # noqa: E402
from robot import arms_only as ao  # noqa: E402
from teleop_common.transform import q_from_axis_angle, q_mul, q_rotate  # noqa: E402
from test_robot_frame import robot_frame_harness  # noqa: E402


def dist(a, b):
    return math.dist(a, b)


class TestSkeletonMaths(unittest.TestCase):
    def setUp(self):
        self.body = ao.ArmsOnlyBody()

    def test_skeleton_file_is_sane(self):
        pos, quat = ao.load_skeleton()
        self.assertEqual(pos[15], (0.0, 0.0, 0.0))
        self.assertGreater(pos[16][1], 0.1)                      # left shoulder on the left (+y)
        self.assertLess(pos[17][1], -0.1)
        self.assertLess(pos[0][2], -0.4)                         # pelvis below the head
        for l, r in ((16, 17), (18, 19), (20, 21), (22, 23), (1, 2)):
            self.assertAlmostEqual(pos[l][0], pos[r][0])
            self.assertAlmostEqual(pos[l][1], -pos[r][1])
            self.assertAlmostEqual(pos[l][2], pos[r][2])
        for q in quat:
            self.assertAlmostEqual(sum(v * v for v in q), 1.0, places=6)

    def test_hand_follows_the_controller_and_bones_keep_their_length(self):
        for left, right in (((0.35, 0.25, -0.3), (0.3, -0.2, -0.45)), ((0.1, 0.5, 0.1), (0.45, 0.0, -0.1)),
                            ((0.0, 0.2, -0.6), (0.2, -0.35, 0.2))):
            j = self.body.joints(left, right, (0, 0, 0, 1))
            self.assertEqual(len(j), 24)
            for (sh, el, wr, hd, side, upper, fore, part), hand in zip(self.body.arm, (left, right)):
                self.assertEqual(j[hd][0], hand)
                self.assertAlmostEqual(dist(j[sh][0], j[el][0]), upper, places=6)
                self.assertAlmostEqual(dist(j[el][0], j[hd][0]), fore, places=6)
                self.assertAlmostEqual(dist(j[el][0], j[wr][0]) + dist(j[wr][0], j[hd][0]), fore, places=6)
                self.assertEqual(j[sh][0], self.body.pos[sh])            # shoulders never move
                self.assertLess(j[el][0][2], max(j[sh][0][2], hand[2]) + 1e-6)   # elbow does not stick up
            for code in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14):
                self.assertEqual(j[code], (self.body.pos[code], self.body.quat[code]))   # the rest stands still
            for p, q in j:
                self.assertAlmostEqual(sum(v * v for v in q), 1.0, places=6)

    def test_hand_out_of_reach_gives_a_straight_arm_not_an_error(self):
        j = self.body.joints((3.0, 0.2, 0.0), (0.3, -0.2, -0.4), (0, 0, 0, 1))
        sh, el, wr, hd = 16, 18, 20, 22
        self.assertEqual(j[hd][0], (3.0, 0.2, 0.0))
        a, b = [x - y for x, y in zip(j[el][0], j[sh][0])], [x - y for x, y in zip(j[hd][0], j[sh][0])]
        cos = sum(x * y for x, y in zip(a, b)) / (math.hypot(*a) * math.hypot(*b))
        self.assertAlmostEqual(cos, 1.0, places=6)

    def test_neutral_pose_gives_back_the_skeleton(self):
        j = self.body.joints(self.body.pos[22], self.body.pos[23], (0, 0, 0, 1))
        for code in (20, 21, 22, 23):
            self.assertLess(dist(j[code][0], self.body.pos[code]), 0.04)   # the wrist lies on a straight forearm
        for code in (18, 19):
            self.assertLess(dist(j[code][0], self.body.pos[code]), 0.12)    # the elbow is a guess

    def test_rotation_helpers(self):
        q = ao.q_between((1, 0, 0), (0, 1, 0))
        for got, want in zip(q_rotate(q, (1, 0, 0)), (0, 1, 0)):
            self.assertAlmostEqual(got, want, places=6)
        q = ao.q_between((1, 0, 0), (-1, 0, 0))
        for got, want in zip(q_rotate(q, (1, 0, 0)), (-1, 0, 0)):
            self.assertAlmostEqual(got, want, places=6)
        self.assertAlmostEqual(ao.heading_of(q_from_axis_angle((0, 0, 1), 0.5)), 0.5, places=6)
        self.assertIsNone(ao.heading_of(q_from_axis_angle((0, 1, 0), -math.pi / 2)))      # looking straight up


class TestBridgeArmsOnly(unittest.TestCase):
    def harness(self):
        h = robot_frame_harness()
        h.core.arms_only = ao.ArmsOnlyBody()
        h.core.origin_mode = "arms"
        tf = h.core.transform
        # which headset axis is "up", and what does a level, forward-looking headset look like?
        self.up = next(e for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1), (-1, 0, 0), (0, -1, 0), (0, 0, -1))
                       if tf.pose(e + (0, 0, 0, 1))[0][2] > 0.99)
        return h

    def send(self, h, head, left, right, xyab=False, grip=0.0, body=None, flags=None):
        def mut(f):
            f.head, f.left_pose, f.right_pose, f.body = head, left, right, body
            f.left.key_one = f.left.key_two = f.right.key_one = f.right.key_two = xyab
            f.left.grip = f.right.grip = grip
            if flags is not None:
                f.flags = flags
        return h.send(mutate=mut)

    def poses(self, yaw=0.0, shift=(0.0, 0.0, 0.0), reach=0.0):
        """Headset and controllers as a rigid group, turned by ``yaw`` about 'up' and moved."""
        q = q_from_axis_angle(self.up, yaw)

        def place(p):
            r = q_rotate(q, p)
            return (r[0] + shift[0], r[1] + shift[1], r[2] + shift[2]) + q
        fwd = self.fwd
        left = tuple(0.3 * f + 0.2 * s - 0.35 * u + reach * f for f, s, u in zip(fwd, self.side, self.up))
        right = tuple(0.3 * f - 0.2 * s - 0.35 * u for f, s, u in zip(fwd, self.side, self.up))
        return place((0.0, 0.0, 0.0)), place(left), place(right)

    def prepare(self, h):
        tf = h.core.transform
        axes = ((1, 0, 0), (0, 1, 0), (0, 0, 1), (-1, 0, 0), (0, -1, 0), (0, 0, -1))
        self.fwd = next(e for e in axes if tf.pose(e + (0, 0, 0, 1))[0][0] > 0.99)
        self.side = next(e for e in axes if tf.pose(e + (0, 0, 0, 1))[0][1] > 0.99)

    def test_works_without_body_tracking_and_ignores_a_body_if_sent(self):
        h = self.harness()
        self.prepare(h)
        out = self.send(h, *self.poses())
        self.assertIsNotNone(out, h.core.last_reason)
        f = pb.decode_robot_frame(out.robot_frame)
        self.assertEqual(len(f.body), 24)
        j = {x.code: x.pos for x in f.body}
        dev = {d.device_type: d.pos for d in f.devices}
        for a, b in zip(j[22], dev[pb.DEVICE_LEFT]):
            self.assertAlmostEqual(a, b, places=5)                 # hand joint sits on the controller
        for a, b in zip(j[23], dev[pb.DEVICE_RIGHT]):
            self.assertAlmostEqual(a, b, places=5)
        for a, b in zip(j[22], (0.3, 0.2, -0.35)):
            self.assertAlmostEqual(a, b, places=5)
        for v in j[15]:
            self.assertAlmostEqual(v, 0.0, places=6)
        junk = [(9.0, 9.0, 9.0, 0.0, 0.0, 0.0, 1.0)] * 24
        out2 = self.send(h, *self.poses(), body=junk)
        self.assertIsNotNone(out2, h.core.last_reason)
        f2 = pb.decode_robot_frame(out2.robot_frame)
        self.assertEqual([x.pos for x in f2.body], [x.pos for x in f.body])

    def test_reference_is_the_headset_wherever_the_operator_stands_or_faces(self):
        results = []
        for yaw, shift in ((0.0, (0.0, 0.0, 0.0)), (1.1, (3.0, -2.0, 0.5)), (-2.4, (-1.0, 4.0, 0.0))):
            h = self.harness()
            self.prepare(h)
            shift = tuple(shift[0] * a + shift[1] * b + shift[2] * c for a, b, c in zip(self.fwd, self.side, self.up))
            out = self.send(h, *self.poses(yaw, shift))
            self.assertIsNotNone(out, h.core.last_reason)
            results.append([x.pos for x in pb.decode_robot_frame(out.robot_frame).body])
        for other in results[1:]:
            for a, b in zip(results[0], other):
                self.assertLess(dist(a, b), 1e-4)

    def test_turning_afterwards_moves_the_hands_until_xyab_is_pressed(self):
        h = self.harness()
        self.prepare(h)
        first = pb.decode_robot_frame(self.send(h, *self.poses()).robot_frame)
        f = None
        for i in range(1, 11):                                     # turn slowly: no tracking jump
            out = self.send(h, *self.poses(0.06 * i))
            self.assertIsNotNone(out, h.core.last_reason)
            f = pb.decode_robot_frame(out.robot_frame)
        j0, j1 = first.body[22].pos, f.body[22].pos
        self.assertGreater(dist(j0, j1), 0.1)                      # the hand really went sideways
        self.assertEqual(h.core.stats["reanchors"], 1)
        f = pb.decode_robot_frame(self.send(h, *self.poses(0.6), xyab=True).robot_frame)
        self.assertEqual(h.core.stats["reanchors"], 2)
        self.assertLess(dist(f.body[22].pos, j0), 1e-4)            # facing the new way is "forward" again
        self.send(h, *self.poses(0.6), xyab=False)
        self.send(h, *self.poses(0.6), xyab=True, grip=1.0)        # not while holding the grips
        self.assertEqual(h.core.stats["reanchors"], 2)

    def _turn_head_only(self, hold):
        h = self.harness()
        h.core.hold_head = hold
        self.prepare(h)
        head, left, right = self.poses()
        outs = [pb.decode_robot_frame(self.send(h, head, left, right).robot_frame)]
        for i in range(1, 8):                                      # the operator looks around, hands still
            q = q_from_axis_angle(self.up, 0.05 * i)
            out = self.send(h, head[:3] + q, left, right)
            self.assertIsNotNone(out, h.core.last_reason)
            outs.append(pb.decode_robot_frame(out.robot_frame))
        heads = [next(d.quat for d in f.devices if d.device_type == pb.DEVICE_HEAD) for f in outs]
        joints = [f.body[15].quat for f in outs]
        return h, heads, joints

    def test_hold_head_passes_on_the_reference_head_pose(self):
        h, heads, joints = self._turn_head_only(hold=True)
        for q in heads[1:]:
            self.assertLess(max(abs(a - b) for a, b in zip(q, heads[0])), 1e-3)
        for q in joints[1:]:
            self.assertLess(max(abs(a - b) for a, b in zip(q, joints[0])), 1e-3)
        # X+Y+A+B takes a new reference: the head is held at the new pose from then on
        head, left, right = self.poses()
        q = q_from_axis_angle(self.up, 0.4)
        self.send(h, head[:3] + q, left, right, xyab=True)
        f = pb.decode_robot_frame(self.send(h, head[:3] + q, left, right).robot_frame)
        self.assertEqual(h.core.stats["reanchors"], 2)
        self.assertIsNotNone(f)

    def test_without_hold_head_the_head_follows(self):
        _, heads, joints = self._turn_head_only(hold=False)
        self.assertGreater(max(abs(a - b) for a, b in zip(heads[-1], heads[0])), 0.05)
        self.assertGreater(max(abs(a - b) for a, b in zip(joints[-1], joints[0])), 0.05)

    def test_missing_controller_is_refused(self):
        from teleop_common import wire
        h = self.harness()
        self.prepare(h)
        self.assertIsNone(self.send(h, *self.poses(), flags=wire.FLAG_HEAD | wire.FLAG_LEFT))
        self.assertEqual(h.core.last_reason, "no_controllers")


if __name__ == "__main__":
    unittest.main()
