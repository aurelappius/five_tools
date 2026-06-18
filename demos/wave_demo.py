#!/usr/bin/env python
"""
wave_demo.py — rolling wave across all fingers using pos_calibrations.pkl.

Each finger flexes fully and extends in sequence: index → major → ring → pinky.
Each finger waits FINGER_DELAY seconds after the previous one starts, then
traces a single sine arch (0 → 1 → 0) over FINGER_PERIOD seconds.
Abduction is held at a per-finger neutral throughout.

Tune the constants below, then:
    pipenv run python wave_demo.py
"""

import os
import sys
import time
import math
import pickle

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "FTServo_Python"))
from scservo_sdk import PortHandler, hls, COMM_SUCCESS

# ── Config ─────────────────────────────────────────────────────────────────────
SERIAL_PORT  = "/dev/cu.usbmodem5B140288021"
BAUD_RATE    = 1_000_000
SPEED        = 50
ACC          = 25
TORQUE_VAL   = 500
TORQUE_REG   = 40
CALIB_FILE   = os.path.join(os.path.dirname(__file__), "..", "pos_calibrations.pkl")

FINGER_PERIOD = 1.2  # seconds for one finger to flex and fully extend
FINGER_DELAY  = 1.4  # seconds between each finger starting its motion
UPDATE_HZ     = 40   # servo command rate

# Per-finger abduction neutral (0=left, 1=right, as seen from back of hand)
ABD_NEUTRAL = {
    "index": 0.25,
    "major": 0.4,
    "ring":  0.8,
    "pinky": 1.0,
}
# ──────────────────────────────────────────────────────────────────────────────

FINGERS = ["index", "major", "ring", "pinky"]

FINGER_CFG = {
    "index": {"distal": 8,  "prox_abd": [7,  9],  "all": [7,  8,  9]},
    "major": {"distal": 5,  "prox_abd": [4,  6],  "all": [4,  5,  6]},
    "ring":  {"distal": 2,  "prox_abd": [1,  3],  "all": [1,  2,  3]},
    "pinky": {"distal": 11, "prox_abd": [10, 12], "all": [10, 11, 12]},
}

CORNER_KEYS = ["ext_left", "ext_right", "flex_left", "flex_right"]


# ── Math ───────────────────────────────────────────────────────────────────────

def lerp(a: float, b: float, t: float) -> int:
    return int(round(a + (b - a) * t))


def bilinear(corners: dict, prox_t: float, abd_t: float) -> dict[int, int]:
    result = {}
    for sid in corners["ext_left"]:
        at_ext  = lerp(corners["ext_left"][sid],  corners["ext_right"][sid],  abd_t)
        at_flex = lerp(corners["flex_left"][sid], corners["flex_right"][sid], abd_t)
        result[sid] = lerp(at_ext, at_flex, prox_t)
    return result


def compute_targets(calib: dict, finger: str,
                    prox_t: float, dist_t: float,
                    abd_t: float = ABD_NEUTRAL) -> dict[int, int]:
    cfg  = FINGER_CFG[finger]
    cd   = calib[finger]
    t    = bilinear(cd["corners"], prox_t, abd_t)
    dsid = cfg["distal"]
    t[dsid] = lerp(cd["distal"]["ext"][dsid], cd["distal"]["flex"][dsid], dist_t)
    return t


# ── Validation ─────────────────────────────────────────────────────────────────

def check_calib(calib: dict) -> list[str]:
    missing = []
    for f in FINGERS:
        if f not in calib:
            missing.append(f); continue
        cd = calib[f]
        for k in ("ext", "flex"):
            if not cd.get("distal", {}).get(k):
                missing.append(f"{f}.distal.{k}")
        for k in CORNER_KEYS:
            if not cd.get("corners", {}).get(k):
                missing.append(f"{f}.corners.{k}")
    return missing


# ── Main ───────────────────────────────────────────────────────────────────────

def main() -> None:
    if not os.path.exists(CALIB_FILE):
        sys.exit(f"Calibration file not found: {CALIB_FILE}\n"
                 f"Run pos_calib/hand_calib_gui.py first.")

    with open(CALIB_FILE, "rb") as f:
        calib = pickle.load(f)

    missing = check_calib(calib)
    if missing:
        sys.exit(f"Incomplete calibration — missing: {missing}")

    print(f"Calibration OK for: {FINGERS}")

    port    = PortHandler(SERIAL_PORT)
    handler = hls(port)
    if not port.openPort():
        sys.exit(f"Cannot open {SERIAL_PORT}")
    if not port.setBaudRate(BAUD_RATE):
        port.closePort()
        sys.exit(f"Cannot set baud rate {BAUD_RATE}")

    print(f"Connected to {SERIAL_PORT}")

    all_servos = sorted({s for cfg in FINGER_CFG.values() for s in cfg["all"]})
    for sid in all_servos:
        handler.write1ByteTxRx(sid, TORQUE_REG, 1)

    total_duration = FINGER_PERIOD + (len(FINGERS) - 1) * FINGER_DELAY
    print(f"Wave running — {total_duration:.1f}s total.\n")

    interval = 1.0 / UPDATE_HZ
    t0 = time.monotonic()

    try:
        while (elapsed := time.monotonic() - t0) < total_duration:
            loop_start = time.monotonic()

            for i, finger in enumerate(FINGERS):
                t_local = elapsed - i * FINGER_DELAY
                if t_local <= 0 or t_local >= FINGER_PERIOD:
                    flex_t = 0.0
                else:
                    flex_t = math.sin(math.pi * t_local / FINGER_PERIOD)

                targets = compute_targets(calib, finger,
                                          prox_t=flex_t, dist_t=flex_t,
                                          abd_t=ABD_NEUTRAL[finger])
                for sid, pos in targets.items():
                    handler.WritePosEx(sid, pos, SPEED, ACC, TORQUE_VAL)

            rem = interval - (time.monotonic() - loop_start)
            if rem > 0:
                time.sleep(rem)

        print("Wave complete — returning to extended position…")
    except KeyboardInterrupt:
        print("\nInterrupted — returning to extended position…")
    finally:
        for finger in FINGERS:
            targets = compute_targets(calib, finger, prox_t=0.0, dist_t=0.0,
                                      abd_t=ABD_NEUTRAL[finger])
            for sid, pos in targets.items():
                handler.WritePosEx(sid, pos, SPEED, ACC, TORQUE_VAL)
        time.sleep(1.5)
        for sid in all_servos:
            handler.write1ByteTxRx(sid, TORQUE_REG, 0)
        port.closePort()
        print("Done.")


if __name__ == "__main__":
    main()
