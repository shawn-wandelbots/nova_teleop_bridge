"""Headset -> robot session datagram ("NTC1"): opens and closes the control page, and
carries the operator's choices and commands from the headset app.

One fixed 20-byte UDP datagram, little-endian:

    4s  magic    b"NTC1"
    B   version  1
    B   kind     1 = hello (sent about once a second while connected), 2 = goodbye,
                 3 = command (sent several times; the robot acts once per counter value)
    H   arg      hello:   low byte = how the robot's head is controlled
                          (0 = not chosen, 1 = follows the operator's head,
                           2 = follows the hands, 3 = locked straight ahead)
                 command: high byte = command (1 = return to the start position),
                          low byte = counter, changed for every new press
                 goodbye: 0
    I   session  random number chosen by the headset for this connection
    4s  word     four capital letters A-Z shown to the operator in the headset
    I   crc32    of the 16 bytes before it

The robot never answers.  Stdlib only.
"""
import struct
import zlib

MAGIC = b"NTC1"
VERSION = 1
HELLO, BYE, COMMAND = 1, 2, 3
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


def unpack(data: bytes):
    """-> (kind, session, word). Raises ValueError for anything that is not a valid datagram."""
    return unpack_ex(data)[:3]


def unpack_ex(data: bytes):
    """-> (kind, session, word, arg). Raises ValueError for anything that is not a valid datagram."""
    if len(data) != SIZE:
        raise ValueError("bad length")
    magic, version, kind, arg, session, word, crc = _S.unpack(data)
    if magic != MAGIC or version != VERSION or kind not in (HELLO, BYE, COMMAND):
        raise ValueError("bad header")
    if (kind == BYE and arg != 0) or (kind == HELLO and arg > HEAD_LOCKED) \
            or (kind == COMMAND and arg >> 8 != CMD_RETURN_TO_START):
        raise ValueError("bad argument")
    if crc != zlib.crc32(data[:-4]) & 0xFFFFFFFF:
        raise ValueError("bad crc")
    if not (word.isalpha() and word.isupper() and all(65 <= c <= 90 for c in word)):
        raise ValueError("bad word")
    return kind, session, word.decode("ascii"), arg
