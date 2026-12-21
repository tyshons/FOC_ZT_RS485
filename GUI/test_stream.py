"""Pure Python regression. No serial port or GUI is opened."""
import io
import struct
from serial_evidence import record, summarize
from legacy_stream import extract, LENGTHS, HEADER, TAIL


def extension(opcode, size):
    payload = bytes([5, opcode]) + bytes(size-7)
    return HEADER + payload + bytes([sum(payload) & 255]) + TAIL


def run():
    tel = extension(0x12, 33)
    health = extension(0x18, 57)
    collisions = 0
    for count in range(1 << 19):
        angle = count * 360 / (1 << 19)
        pos = HEADER + struct.pack('<ff', angle, 100) + TAIL
        code, frame, rest, lost = extract(pos + tel + health)
        assert code == 0 and frame == pos and rest == tel + health and not lost
        if pos[2] == 5 and pos[3] in LENGTHS:
            collisions += 1
            pending = b''
            outputs = []
            for b in pos + tel + health:
                pending += bytes([b])
                while pending:
                    op, packet, pending, lost = extract(pending)
                    assert not lost
                    if packet is None:
                        break
                    outputs.append(packet)
            assert outputs == [pos, tel, health]
    assert collisions >= 51
    for op, sizes in LENGTHS.items():
        for size in sizes:
            frame = extension(op, size)
            assert extract(frame) == (op, frame, b'', 0)
    bad = bytearray(health)
    bad[7] ^= 1
    assert extract(bytes(bad) + tel)[1] == tel
    assert extract(b'garbage\xa5')[2] == b'\xa5'
    for bad_angle in [float('nan'), float('inf'), -1, 360]:
        assert extract(HEADER + struct.pack('<ff', bad_angle, 1) + TAIL + tel)[1] == tel
    log = io.StringIO()
    record(log,"tx",tel)
    record(log,"rx",pos[:7])
    record(log,"rx",pos[7:] + tel + health + HEADER + bytes(8) + TAIL)
    log.seek(0)
    result = summarize(log)
    assert result["positions"] == 2 and result["health"] == result["telemetry"] == 1
    assert result["zero_transitions"] == [1, 1] and result["discarded_bytes"] == 0
    print("PASS 524288 positions, 51 collisions, split, damaged and concatenated frames")


if __name__ == '__main__':
    run()
