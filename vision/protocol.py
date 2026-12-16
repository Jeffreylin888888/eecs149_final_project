"""Wire format of the Raspberry Pi -> laptop camera stream.

One TCP connection, Pi to laptop only. Each frame is a fixed 24-byte header followed by
the encoded image:

    offset  size  field
    0       4     magic      b"RCAM"
    4       1     version    1
    5       1     format     1 = JPEG
    6       2     reserved   0
    8       4     seq        frame counter on the Pi, restarts at 0 with the client
    12      8     t_capture  Pi wall clock at capture, seconds (float64)
    20      4     length     payload bytes that follow

All fields are big-endian. `tools/rslk_camera_client.py` is copied to the Pi on its own,
so it repeats these constants; `tests/test_vision_link.py` checks the two stay equal.
"""

import struct

MAGIC = b"RCAM"
VERSION = 1
FORMAT_JPEG = 1
HEADER = struct.Struct("!4sBBHIdI")
MAX_PAYLOAD = 8 * 1024 * 1024
DEFAULT_PORT = 5002


class ProtocolError(ValueError):
    """The peer sent something that is not a camera frame."""


def pack_frame(seq, t_capture, payload, fmt=FORMAT_JPEG):
    """Header and payload as one buffer, ready for sendall()."""
    if len(payload) > MAX_PAYLOAD:
        raise ProtocolError(f"frame of {len(payload)} bytes exceeds {MAX_PAYLOAD}")
    header = HEADER.pack(MAGIC, VERSION, fmt, 0, seq & 0xFFFFFFFF, float(t_capture), len(payload))
    return header + bytes(payload)


def unpack_header(data):
    """Return (format, seq, t_capture, length) or raise ProtocolError."""
    magic, version, fmt, _reserved, seq, t_capture, length = HEADER.unpack(data)
    if magic != MAGIC:
        raise ProtocolError(f"bad magic {magic!r}")
    if version != VERSION:
        raise ProtocolError(f"unsupported protocol version {version}")
    if length > MAX_PAYLOAD:
        raise ProtocolError(f"frame of {length} bytes exceeds {MAX_PAYLOAD}")
    return fmt, seq, t_capture, length
