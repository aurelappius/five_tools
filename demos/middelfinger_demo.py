#!/usr/bin/env python
"""
middelfinger.py — middle finger gesture using pos_calibrations.pkl.

Major stays extended; index, ring, and pinky fold down.
Smoothly transitions in, holds, then returns to extended.

    pipenv run python middelfinger.py
"""

import os
import sys
import time
import math
import pickle

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "FTServo_Python"))
from scservo_sdk import PortHandler, hls, COMM_SUCCESS

# ── Config ─────────────────────────────────────────────────────────────────────
SERIAL_PORT     = "/dev/cu.usbmodem5B140288021"
BAUD_RATE       = 1_000_000
SPEED           = 50
ACC             = 25
TORQUE_VAL      = 500
TORQUE_REG      = 40
CALIB_FILE      = os.path.join(os.path.dirname(__file__), "..", "pos_calibrations.pkl")

TRANSITION_TIME = 1.0   # seconds to move into / out of the gesture
HOLD_TIME       = 2.0   # seconds to hold
UPDATE_HZ       = 40

ABD_NEUTRAL = {
    "index": 0.5,
    "major": 0.4,
    "ring":  0.8,
    "pinky": 1.0,
}

# flex_t target per finger: 0 = extended, 1 = fully flexed
POSE = {
    "index": 1.0,
    "major": 0.0,
    "ring":  1.0,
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
                    abd_t: float) -> dict[int, int]:
    cfg  = FINGER_CFG[finger]
    cd   = calib[finger]
    t    = bilinear(cd["corners"], prox_t, abd_t)
    dsid = cfg["distal"]
    t[dsid] = lerp(cd["distal"]["ext"][dsid], cd["distal"]["flex"][dsid], dist_t)
    return t


def send_pose(handler, calib: dict, flex_scale: float) -> None:
    """Send all fingers at flex_scale * their POSE target."""
    for finger in FINGERS:
        flex_t = POSE[finger] * flex_scale
        targets = compute_targets(calib, finger,
                                  prox_t=flex_t, dist_t=flex_t,
                                  abd_t=ABD_NEUTRAL[finger])
        for sid, pos in targets.items():
            handler.WritePosEx(sid, pos, SPEED, ACC, TORQUE_VAL)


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


def main() -> None:
    if not os.path.exists(CALIB_FILE):
        sys.exit(f"Calibration file not found: {CALIB_FILE}")
    with open(CALIB_FILE, "rb") as f:
        calib = pickle.load(f)
    missing = check_calib(calib)
    if missing:
        sys.exit(f"Incomplete calibration — missing: {missing}")

    port    = PortHandler(SERIAL_PORT)
    handler = hls(port)
    if not port.openPort():
        sys.exit(f"Cannot open {SERIAL_PORT}")
    if not port.setBaudRate(BAUD_RATE):
        port.closePort()
        sys.exit(f"Cannot set baud rate {BAUD_RATE}")

    all_servos = sorted({s for cfg in FINGER_CFG.values() for s in cfg["all"]})
    for sid in all_servos:
        handler.write1ByteTxRx(sid, TORQUE_REG, 1)

    total = 2 * TRANSITION_TIME + HOLD_TIME
    print(f"🖕  Middle finger — {total:.1f}s total. Ctrl+C to abort.")

    interval = 1.0 / UPDATE_HZ
    t0 = time.monotonic()

    try:
        while (elapsed := time.monotonic() - t0) < total:
            loop_start = time.monotonic()

            if elapsed < TRANSITION_TIME:
                # ease in: 0 → 1
                flex_scale = 0.5 - 0.5 * math.cos(math.pi * elapsed / TRANSITION_TIME)
            elif elapsed < TRANSITION_TIME + HOLD_TIME:
                flex_scale = 1.0
            else:
                # ease out: 1 → 0
                t_out = elapsed - TRANSITION_TIME - HOLD_TIME
                flex_scale = 0.5 + 0.5 * math.cos(math.pi * t_out / TRANSITION_TIME)

            send_pose(handler, calib, flex_scale)

            rem = interval - (time.monotonic() - loop_start)
            if rem > 0:
                time.sleep(rem)

        print("Done.")
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        send_pose(handler, calib, 0.0)
        time.sleep(1.0)
        for sid in all_servos:
            handler.write1ByteTxRx(sid, TORQUE_REG, 0)
        port.closePort()


if __name__ == "__main__":
    main()
