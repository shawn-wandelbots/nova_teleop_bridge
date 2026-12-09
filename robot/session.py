"""Headset -> robot session datagram ("NTC1"): opens and closes the control page, and
carries the operator's choices and commands from the headset app.

One fixed 20-byte UDP datagram, little-endian:

    4s  magic    b"NTC1"
    B   version  1
    B   kind     1 = hello (sent about once a second while connected), 2 = goodbye,
                 3 = command (sent several times; the robot acts once per counter value),
                 4 = options (sent with every hello; older robots ignore this kind)
                 5 = state, the only robot -> headset kind: the robot's answer to each hello,
                     sent to the address and port the hello came from (older headsets ignore it)
    H   arg      hello:   low byte = how the robot's head is controlled
                          (0 = not chosen, 1 = follows the operator's head,
                           2 = follows the hands, 3 = locked straight ahead)
                 command: high byte = command (1 = return to the start position),
                          low byte = counter, changed for every new press
                 goodbye: 0
                 options: low byte = head tilt in degrees + 64 (so -30..60 is sent as 34..124),
                          high byte bit 0 = "no sensors" (arms only, no motion trackers)
                 state:   bits, see STATE_* below.  "known" bits are clear when the robot's teleop
                          program does not answer (it only runs in teleoperation mode)
    I   session  random number chosen by the headset for this connection
    4s  word     four capital letters A-Z shown to the operator in the headset
    I   crc32    of the 16 bytes before it

The robot answers hellos with one state datagram and nothing else.  Stdlib only.
"""
import struct
import zlib

MAGIC = b"NTC1"
VERSION = 1
HELLO, BYE, COMMAND, OPTIONS, STATE = 1, 2, 3, 4, 5
# state bits (robot -> headset)
STATE_UNLOCKED = 1 << 0          # someone typed the word on the control page
STATE_TELEOP = 1 << 1            # the robot is in teleoperation mode
STATE_LIVE = 1 << 2              # the headset link is live (passed on to the robot), not test mode
STATE_FRAMES = 1 << 3            # valid headset frames are arriving
STATE_CALIB_KNOWN, STATE_CALIBRATED = 1 << 4, 1 << 5
STATE_INCR_KNOWN, STATE_INCREMENTAL = 1 << 6, 1 << 7      # "incremental mode": one arm per grip
STATE_HEAD_KNOWN, STATE_HEAD_OK = 1 << 8, 1 << 9          # the robot reports the head mode chosen
STATE_ALL = (1 << 10) - 1
TILT_BIAS, MIN_TILT_DEG, MAX_TILT_DEG = 64, -30, 60
HEAD_UNSET, HEAD_OPERATOR, HEAD_HANDS, HEAD_LOCKED = 0, 1, 2, 3
CMD_RETURN_TO_START = 1
DEFAULT_PORT = 39502
_S = struct.Struct("<4sBBHI4sI")
SIZE = _S.size


def pack(kind: int, session: int, word: str, arg: int = 0) -> bytes:
    w = word.upper().encode("ascii")
    if len(w) != 4 or not w.isalpha():
        raise ValueError("word must be four letters")
    body = _S.pack(MAGIC, VERSION, kind, arg & 0xFFFF, session & 0xFFFFFFFF, w, 0)[:-4]
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)


def pack_options(session: int, word: str, tilt_deg: int, arms_only: bool) -> bytes:
    if not MIN_TILT_DEG <= tilt_deg <= MAX_TILT_DEG:
        raise ValueError("tilt out of range")
    return pack(OPTIONS, session, word, (int(bool(arms_only)) << 8) | (tilt_deg + TILT_BIAS))


def pack_state(session: int, word: str, bits: int) -> bytes:
    if bits & ~STATE_ALL:
        raise ValueError("unknown state bits")
    return pack(STATE, session, word, bits)


def unpack_state(data: bytes):
    """-> (session, word, bits) of a valid state datagram. Raises ValueError otherwise."""
    if len(data) != SIZE:
        raise ValueError("bad length")
    magic, version, kind, arg, session, word, crc = _S.unpack(data)
    if magic != MAGIC or version != VERSION or kind != STATE or arg & ~STATE_ALL:
        raise ValueError("not a state datagram")
    if crc != zlib.crc32(data[:-4]) & 0xFFFFFFFF:
        raise ValueError("bad crc")
    return session, word.decode("ascii", "replace"), arg


def parse_options(arg: int):
    """-> (tilt_deg, arms_only) from the arg of a valid options datagram."""
    return (arg & 0xFF) - TILT_BIAS, bool(arg >> 8 & 1)


def unpack(data: bytes):
    """-> (kind, session, word). Raises ValueError for anything that is not a valid datagram."""
    return unpack_ex(data)[:3]


def unpack_ex(data: bytes):
    """-> (kind, session, word, arg). Raises ValueError for anything that is not a valid datagram."""
    if len(data) != SIZE:
        raise ValueError("bad length")
    magic, version, kind, arg, session, word, crc = _S.unpack(data)
    if magic != MAGIC or version != VERSION or kind not in (HELLO, BYE, COMMAND, OPTIONS):
        raise ValueError("bad header")
    if (kind == BYE and arg != 0) or (kind == HELLO and arg > HEAD_LOCKED) \
            or (kind == COMMAND and arg >> 8 != CMD_RETURN_TO_START) \
            or (kind == OPTIONS and (arg >> 8 > 1 or not MIN_TILT_DEG <= (arg & 0xFF) - TILT_BIAS <= MAX_TILT_DEG)):
        raise ValueError("bad argument")
    if crc != zlib.crc32(data[:-4]) & 0xFFFFFFFF:
        raise ValueError("bad crc")
    if not (word.isalpha() and word.isupper() and all(65 <= c <= 90 for c in word)):
        raise ValueError("bad word")
    return kind, session, word.decode("ascii"), arg
