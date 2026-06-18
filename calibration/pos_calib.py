#!/usr/bin/env python
"""
pos_calib.py — record named joint-position extremes for the FTServo hand.

For each finger × joint-type × extreme (min/max), the script:
  1. Releases torque on the relevant servo(s) so you can move the finger freely.
  2. Prompts you to place the finger at the target extreme.
  3. Reads back servo positions when you press Enter.
  4. Saves incrementally to pos_calibrations.pkl after every step.

Saved structure:
    {
      "index": {
        "distal_flex": {"min": {8: <pos>}, "max": {8: <pos>}},
        "prox_flex":   {"min": {7: <pos>, 9: <pos>}, "max": {...}},
        "abd": {
          "ext_left":  {7: <pos>, 9: <pos>},   # prox extended, abd leftmost
          "ext_right": {7: <pos>, 9: <pos>},   # prox extended, abd rightmost
          "flex_left": {7: <pos>, 9: <pos>},   # prox flexed,   abd leftmost
          "flex_right":{7: <pos>, 9: <pos>},   # prox flexed,   abd rightmost
        },
      },
      "major": { ... },
      "ring":  { ... },
      "pinky": { ... },
    }
"""

import os
import sys
import pickle
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "FTServo_Python"))
from scservo_sdk import PortHandler, hls, COMM_SUCCESS

SERIAL_PORT = "/dev/cu.usbmodem5B140288021"
BAUD_RATE   = 1_000_000
OUTPUT_FILE = "pos_calibrations.pkl"

TORQUE_ENABLE_REG = 40

# Servos to record for each joint type per finger.
# distal_flex: 8 (index), 4 (major), 2 (ring), 11 (pinky)
# prox_flex / abd: derived from PRIMITIVES in hand_demo.py
FINGER_SERVOS: dict[str, dict[str, list[int]]] = {
    "index": {
        "distal_flex": [8],
        "prox_flex":   [7, 9],
        "abd":         [7, 9],
    },
    "major": {
        "distal_flex": [5],
        "prox_flex":   [4, 6],
        "abd":         [4, 6],
    },
    "ring": {
        "distal_flex": [2],
        "prox_flex":   [1, 3],
        "abd":         [1, 3],
    },
    "pinky": {
        "distal_flex": [11],
        "prox_flex":   [10, 12],
        "abd":         [10, 12],
    },
}

FINGERS = ["index", "major", "ring", "pinky"]
JOINTS  = ["distal_flex", "prox_flex", "abd"]

EXTREME_LABELS: dict[str, list[tuple[str, str]]] = {
    "distal_flex": [
        ("min", "fully EXTENDED — distal joint straight"),
        ("max", "fully FLEXED  — distal joint curled"),
    ],
    "prox_flex": [
        ("min", "fully EXTENDED — proximal joint straight"),
        ("max", "fully FLEXED  — proximal joint curled"),
    ],
    "abd": [
        ("ext_left",  "prox EXTENDED  — leftmost  (as seen from back of hand)"),
        ("ext_right", "prox EXTENDED  — rightmost (as seen from back of hand)"),
        ("flex_left", "prox FLEXED    — leftmost  (as seen from back of hand)"),
        ("flex_right","prox FLEXED    — rightmost (as seen from back of hand)"),
    ],
}


def set_torque(handler: hls, servo_ids: list[int], enable: bool) -> None:
    val = 1 if enable else 0
    for sid in servo_ids:
        handler.write1ByteTxRx(sid, TORQUE_ENABLE_REG, val)
    time.sleep(0.05)


def read_positions(handler: hls, servo_ids: list[int]) -> dict[int, int]:
    out: dict[int, int] = {}
    for sid in servo_ids:
        pos, _, result, _ = handler.ReadPosSpeed(sid)
        if result == COMM_SUCCESS:
            out[sid] = pos
        else:
            print(f"  WARNING: could not read servo {sid}")
    return out


def all_servo_ids() -> list[int]:
    seen: set[int] = set()
    for joints in FINGER_SERVOS.values():
        for ids in joints.values():
            seen.update(ids)
    return sorted(seen)


def main() -> None:
    port    = PortHandler(SERIAL_PORT)
    handler = hls(port)

    if not port.openPort():
        sys.exit(f"Cannot open {SERIAL_PORT}")
    if not port.setBaudRate(BAUD_RATE):
        port.closePort()
        sys.exit(f"Cannot set baud rate {BAUD_RATE}")

    print(f"Connected to {SERIAL_PORT} @ {BAUD_RATE} baud")

    set_torque(handler, all_servo_ids(), False)
    print("Torque disabled on all servos.")

    print()
    print("=" * 62)
    print("  FTServo Hand — Position Calibration")
    print("=" * 62)
    print()
    print("  All servos are free — move any finger at any time.")
    print("  Move the finger to the target position, then press Enter.")
    print("  Progress is saved after every step — Ctrl+C to abort safely.")
    print()

    if os.path.exists(OUTPUT_FILE):
        with open(OUTPUT_FILE, "rb") as f:
            calibrations: dict = pickle.load(f)
        print(f"  Loaded existing {OUTPUT_FILE} — will update in place.")
    else:
        calibrations = {}

    total  = len(FINGERS) * sum(len(EXTREME_LABELS[j]) for j in JOINTS)
    done   = 0

    try:
        for finger in FINGERS:
            calibrations.setdefault(finger, {})
            print()
            print(f"{'─' * 62}")
            print(f"  FINGER: {finger.upper()}")
            print(f"{'─' * 62}")

            for joint in JOINTS:
                calibrations[finger].setdefault(joint, {})
                servo_ids = FINGER_SERVOS[finger][joint]

                for key, label in EXTREME_LABELS[joint]:
                    done += 1
                    print()
                    print(f"  [{done}/{total}]  {finger.upper()}  ·  {joint}  →  {label}")
                    print(f"  Servos: {servo_ids}")

                    input("  Move finger, then press Enter… ")

                    positions = read_positions(handler, servo_ids)
                    calibrations[finger][joint][key] = positions

                    print(f"  Recorded: {positions}")

                    with open(OUTPUT_FILE, "wb") as f:
                        pickle.dump(calibrations, f)

    except KeyboardInterrupt:
        print("\n\nInterrupted — partial calibration saved.")
    finally:
        set_torque(handler, all_servo_ids(), True)
        port.closePort()
        print("Port closed.")

    print()
    print("=" * 62)
    print(f"  Saved to: {OUTPUT_FILE}")
    print("=" * 62)
    print()
    for finger, joints in calibrations.items():
        print(f"  {finger}:")
        for joint, extremes in joints.items():
            print(f"    {joint}:")
            for extreme, positions in extremes.items():
                print(f"      {extreme}: {positions}")


if __name__ == "__main__":
    main()
