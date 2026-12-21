"""Optional host-side raw capture and offline summary. Does not open COM ports."""
import argparse
import json
import os
import struct
import time
from datetime import datetime
from pathlib import Path

from legacy_stream import extract


def open_capture():
    folder = os.environ.get("TURNTABLE_LOG_DIR")
    if folder:
        root = Path(folder)
        root.mkdir(parents=True, exist_ok=True)
        name = datetime.now().strftime("turntable-%Y%m%d-%H%M%S-%f.jsonl")
        return (root / name).open("x", encoding="ascii", buffering=1)
    return None


def record(stream, direction, data):
    stream.write(json.dumps({"ns": time.monotonic_ns(), "dir": direction,
                             "hex": bytes(data).hex()}) + "\n")


def summarize(source):
    buf = b""
    last = None
    report = dict(rx_bytes=0, tx_bytes=0, discarded_bytes=0, positions=0, telemetry=0,
                  health=0, max_position_gap_ms=0, zero_transitions=[0, 0],
                  max_valid_age_ms=[0, 0], invalid_age=[0, 0], fault_frames={},
                  examples=[], counter_first=None, counter_last=None)
    angles = None
    for row in source:
        item = json.loads(row)
        ns = item["ns"]
        data = bytes.fromhex(item["hex"])
        if item["dir"] == "tx":
            report["tx_bytes"] += len(data)
            continue
        if item["dir"] != "rx":
            raise ValueError("Unknown capture direction")
        report["rx_bytes"] += len(data)
        buf += data
        while buf:
            op, frame, buf, lost = extract(buf)
            report["discarded_bytes"] += lost
            if not frame:
                break
            if op == 0:
                report["positions"] += 1
                if last is not None:
                    report["max_position_gap_ms"] = max(report["max_position_gap_ms"],
                                                         (ns-last)/1e6)
                last = ns
                values = struct.unpack_from("<ff", frame, 2)
                for axis in range(2):
                    if angles and angles[axis] != 0 and values[axis] == 0:
                        report["zero_transitions"][axis] += 1
                        if len(report["examples"]) < 20:
                            report["examples"].append(dict(ns=ns, axis=axis, previous=angles[axis],
                                                           frame=frame.hex()))
                angles = values
            elif op == 0x12:
                report["telemetry"] += 1
            elif op == 0x18 and len(frame) == 57:
                report["health"] += 1
                counters = struct.unpack_from("<12I", frame, 6)
                if report["counter_first"] is None:
                    report["counter_first"] = counters[2:]
                report["counter_last"] = counters[2:]
                for axis in range(2):
                    fault = frame[4+axis]
                    if fault:
                        key = f"{axis}/{fault}"
                        faults = report["fault_frames"]
                        faults[key] = faults.get(key, 0) + 1
                    age = counters[axis]
                    if age == 0xffffffff:
                        report["invalid_age"][axis] += 1
                    else:
                        report["max_valid_age_ms"][axis] = max(age, report["max_valid_age_ms"][axis])
    report["partial_bytes"] = len(buf)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    with parser.parse_args().log.open(encoding="ascii") as source:
        print(json.dumps(summarize(source), indent=2))
