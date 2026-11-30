"""Arms-only teleoperation: a body skeleton made from the headset and the two controllers.

The robot's teleop input wants 24 body joints in every frame.  Normally they come from the
headset's body tracking, which needs the motion trackers.  Without trackers this module
supplies them instead:

  * torso, legs and feet: a fixed, neutral standing skeleton (config/arms_only_skeleton.json).
    The operator's real legs and torso are simply not known, so the robot is told "standing
    still" for them.
  * head: the fixed head joint, turned the way the headset has turned since the reference
    was taken.
  * arms: the hand joint sits at the controller; elbow and wrist are placed between the fixed
    shoulder and the hand with the skeleton's own bone lengths (the elbow hangs down and a
    little outwards).  This is a plausible arm, not a measured one.

This is the one place where the bridge makes data up, and only when arms-only is switched on.
It is meant for the robot's incremental mode, in which the arms follow the controllers and
the body's arm joints are not used for the arm targets.

Frame: metres, x forward, y left, z up, head joint at the origin.  Stdlib only.
"""
from __future__ import annotations

import json
import math
import os
from typing import List, Sequence, Tuple

from teleop_common.transform import q_conj, q_mul, q_normalize, q_rotate

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]

HEAD = 15
# (shoulder, elbow, wrist, hand, side sign: +1 = left)
ARMS = ((16, 18, 20, 22, 1.0), (17, 19, 21, 23, -1.0))
DEFAULT_SKELETON = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                "config", "arms_only_skeleton.json")


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _mul(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _len(a):
    return math.sqrt(_dot(a, a))


def _unit(a, fallback=(1.0, 0.0, 0.0)):
    n = _len(a)
    return _mul(a, 1.0 / n) if n > 1e-9 else fallback


def q_between(a: Vec3, b: Vec3) -> Quat:
    """Shortest rotation that turns direction ``a`` into direction ``b``."""
    a, b = _unit(a), _unit(b)
    d = max(-1.0, min(1.0, _dot(a, b)))
    if d > 1.0 - 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    if d < -1.0 + 1e-9:                                # opposite: any axis at right angles will do
        axis = _unit(_cross(a, (1.0, 0.0, 0.0)), _unit(_cross(a, (0.0, 1.0, 0.0))))
        return (axis[0], axis[1], axis[2], 0.0)
    axis = _cross(a, b)
    return q_normalize((axis[0], axis[1], axis[2], 1.0 + d))


def heading_of(q_head: Quat):
    """Yaw (radians) of the direction the head faces, or None when looking straight up or down."""
    fx, fy, fz = q_rotate(q_head, (1.0, 0.0, 0.0))
    if math.hypot(fx, fy) < 0.35:
        return None
    return math.atan2(fy, fx)


def load_skeleton(path: str = DEFAULT_SKELETON):
    with open(path) as fh:
        joints = json.load(fh)["joints"]
    if len(joints) != 24 or any(len(j) != 7 for j in joints):
        raise ValueError("%s must hold 24 joints of 7 numbers" % path)
    for j in joints:
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in j):
            raise ValueError("%s holds a value that is not a number" % path)
    pos = [tuple(float(v) for v in j[:3]) for j in joints]
    quat = [q_normalize(tuple(float(v) for v in j[3:])) for j in joints]
    if _len(pos[HEAD]) > 1e-6:
        raise ValueError("%s: the head joint must be at the origin" % path)
    return pos, quat


def solve_arm(shoulder: Vec3, hand: Vec3, upper: float, fore: float, side: float) -> Vec3:
    """Elbow position for a two-bone arm.  The elbow goes down and a little outwards
    (``side``: +1 = left arm).  A hand out of reach gives a straight arm towards it."""
    to_hand = _sub(hand, shoulder)
    d = _len(to_hand)
    axis = _unit(to_hand, (1.0, 0.0, 0.0))
    reach = upper + fore
    if d >= reach - 1e-6:
        return _add(shoulder, _mul(axis, upper))
    d = max(d, abs(upper - fore) + 1e-6)
    along = (upper * upper - fore * fore + d * d) / (2.0 * d)        # shoulder -> foot of the elbow
    out = math.sqrt(max(upper * upper - along * along, 0.0))
    pole = (-0.2, 0.45 * side, -1.0)                                  # where the elbow tends to
    perp = _sub(pole, _mul(axis, _dot(pole, axis)))
    perp = _unit(perp, _unit(_cross(axis, (0.0, side, 0.0))))
    return _add(shoulder, _add(_mul(axis, along), _mul(perp, out)))


class ArmsOnlyBody:
    """Builds the 24 joints for one frame.  See the module text for what is real and what is not."""

    def __init__(self, skeleton_path: str = DEFAULT_SKELETON):
        self.pos, self.quat = load_skeleton(skeleton_path)
        self.arm = []
        for sh, el, wr, hd, side in ARMS:
            upper = _len(_sub(self.pos[el], self.pos[sh]))
            fore = _len(_sub(self.pos[hd], self.pos[el]))            # elbow to hand, through the wrist
            wrist_part = _len(_sub(self.pos[wr], self.pos[el])) / fore
            self.arm.append((sh, el, wr, hd, side, upper, fore, wrist_part))

    def joints(self, left_hand: Vec3, right_hand: Vec3, head_turn: Quat) -> List[Tuple[Vec3, Quat]]:
        """``left_hand`` / ``right_hand``: controller positions.  ``head_turn``: how the headset has
        turned since the reference was taken.  Returns 24 (position, orientation)."""
        pos, quat = list(self.pos), list(self.quat)
        quat[HEAD] = q_normalize(q_mul(head_turn, self.quat[HEAD]))
        for (sh, el, wr, hd, side, upper, fore, wrist_part), hand in zip(self.arm, (left_hand, right_hand)):
            elbow = solve_arm(self.pos[sh], hand, upper, fore, side)
            wrist = _add(elbow, _mul(_sub(hand, elbow), wrist_part))
            # each arm joint keeps its orientation from the skeleton, turned as its bone has turned
            turn_upper = q_between(_sub(self.pos[el], self.pos[sh]), _sub(elbow, self.pos[sh]))
            turn_fore = q_between(_sub(self.pos[hd], self.pos[el]), _sub(hand, elbow))
            pos[el], pos[wr], pos[hd] = elbow, wrist, hand
            quat[sh] = q_normalize(q_mul(turn_upper, self.quat[sh]))
            for j in (el, wr, hd):
                quat[j] = q_normalize(q_mul(turn_fore, self.quat[j]))
        return list(zip(pos, quat))


def head_turn_since(q_now: Quat, q_reference: Quat) -> Quat:
    return q_normalize(q_mul(q_now, q_conj(q_reference)))
