"""Read legacy replies without consuming unverified extension lengths."""
import struct

HEADER = b'\xa5\x5a'
TAIL = b'\r\n'
LENGTHS = {0x11: (22,), 0x12: (33,), 0x14: (16,), 0x16: (33,),
           0x17: (23,), 0x18: (57, 40, 24), 0x19: (21,), 0x1a: (37,),
           0x1c: (67,), 0x1d: (80, 51), 0x1e: (35,), 0x1f: (79,),
           0x21: (37,), 0x22: (23,)}


def extract(buf):
    """Return (opcode or 0 for position, frame, remainder, discarded bytes).
    A partial frame stays buffered. A float may start with a valid opcode.
    """
    start = 0
    while True:
        i = buf.find(HEADER, start)
        if i == -1:
            keep = int(buf.endswith(HEADER[:1]))
            return None, None, buf[len(buf)-keep:], len(buf)-keep
        available = len(buf) - i
        if available < 12:
            return None, None, buf[i:], i
        opcode = buf[i+3]
        sizes = LENGTHS.get(opcode, ()) if buf[i+2] == 5 else ()
        for size in sizes:
            if available >= size and buf[i+size-2:i+size] == TAIL:
                frame = buf[i:i+size]
                if (sum(frame[2:-3]) & 255) == frame[-3]:
                    return opcode, frame, buf[i+size:], i
        if buf[i+10:i+12] == TAIL:
            angles = struct.unpack_from('<ff', buf, i+2)
            if all(0 <= a < 360 for a in angles):
                # A short read can end inside an extension. Wait for the
                # next header or sufficient data to disprove that extension.
                if not sizes or available >= sizes[0] or buf[i+12:i+14] == HEADER:
                    return 0, buf[i:i+12], buf[i+12:], i
        if sizes and available < sizes[0]:
            return None, None, buf[i:], i
        start = i + 1
