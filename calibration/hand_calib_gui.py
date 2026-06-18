#!/usr/bin/env python
"""
hand_calib_gui.py — calibrate and test all four fingers.

Tab buttons switch between INDEX / MAJOR / RING / PINKY.
Each finger has its own calibration data and slider state.

CALIBRATION panel (torque always OFF):
  Record 6 positions per finger:
    Distal extended / flexed
    Prox extended + Abd left / right     ┐ bilinear
    Prox flexed   + Abd left / right     ┘ interpolation

CONTROL panel:
  Distal, Prox, Abd sliders.
  Bilinear interpolation maps (prox_t, abd_t) → relevant servo targets.
  "Send" drives the active finger's servos (torque must be ON).

Saves/loads all fingers to pos_calibrations.pkl.
Run from project root:
    pipenv run python pos_calib/hand_calib_gui.py
"""

import os
import sys
import queue
import threading
import time
import pickle

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "FTServo_Python"))
from scservo_sdk import PortHandler, hls, COMM_SUCCESS

import matplotlib.pyplot as plt
from matplotlib.widgets import Button, Slider

# ── Hardware ───────────────────────────────────────────────────────────────────
SERIAL_PORT = "/dev/cu.usbmodem5B140288021"
BAUD_RATE   = 1_000_000
SPEED       = 100
ACC         = 50
TORQUE_VAL  = 500
POLL_HZ     = 20
TORQUE_REG  = 40
CALIB_FILE  = "pos_calibrations.pkl"

# Per-finger servo config.
# distal:   single servo for the DIP joint.
# prox_abd: two servos shared by PIP flexion and abduction (bilinearly coupled).
# all:      full servo group for this finger (live display + torque control).
FINGERS = ["index", "major", "ring", "pinky"]

FINGER_CFG = {
    "index": {"distal": 8,  "prox_abd": [7,  9],  "all": [7,  8,  9]},
    "major": {"distal": 5,  "prox_abd": [4,  6],  "all": [4,  5,  6]},
    "ring":  {"distal": 2,  "prox_abd": [1,  3],  "all": [1,  2,  3]},
    "pinky": {"distal": 11, "prox_abd": [10, 12], "all": [10, 11, 12]},
}

ALL_SERVOS = sorted({s for cfg in FINGER_CFG.values() for s in cfg["all"]})

CORNER_KEYS = ["ext_left", "ext_right", "flex_left", "flex_right"]
CORNER_LABEL = {
    "ext_left":  "Prox EXT  + Abd LEFT",
    "ext_right": "Prox EXT  + Abd RIGHT",
    "flex_left": "Prox FLEX + Abd LEFT",
    "flex_right": "Prox FLEX + Abd RIGHT",
}

# (header colour, light background colour)
FINGER_COLOR = {
    "index": ("#1565c0", "#bbdefb"),
    "major": ("#2e7d32", "#c8e6c9"),
    "ring":  ("#e65100", "#ffe0b2"),
    "pinky": ("#880e4f", "#fce4ec"),
}


# ── Math ───────────────────────────────────────────────────────────────────────

def lerp(a: float, b: float, t: float) -> int:
    return int(round(a + (b - a) * t))


def bilinear(corners: dict, prox_t: float, abd_t: float) -> dict[int, int]:
    """Bilinear interpolation over 4 (prox, abd) corner positions."""
    result = {}
    for sid in corners["ext_left"]:
        at_ext  = lerp(corners["ext_left"][sid],  corners["ext_right"][sid],  abd_t)
        at_flex = lerp(corners["flex_left"][sid], corners["flex_right"][sid], abd_t)
        result[sid] = lerp(at_ext, at_flex, prox_t)
    return result


# ── Background thread ──────────────────────────────────────────────────────────

class HandThread(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self._q: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self._positions: dict[int, int] = {}
        self.connected = False
        self.error_msg = ""

    def get_positions(self) -> dict[int, int]:
        with self._lock:
            return dict(self._positions)

    def set_torque(self, servo_ids: list[int], enable: bool) -> None:
        self._q.put(("torque", list(servo_ids), enable))

    def write_pos(self, targets: dict[int, int]) -> None:
        self._q.put(("write", dict(targets)))

    def run(self) -> None:
        port    = PortHandler(SERIAL_PORT)
        handler = hls(port)
        if not port.openPort():
            self.error_msg = f"Cannot open {SERIAL_PORT}"; return
        if not port.setBaudRate(BAUD_RATE):
            self.error_msg = f"Cannot set baud rate {BAUD_RATE}"
            port.closePort(); return

        self.connected = True
        for sid in ALL_SERVOS:
            handler.write1ByteTxRx(sid, TORQUE_REG, 0)

        interval = 1.0 / POLL_HZ
        try:
            while True:
                t0 = time.monotonic()

                while True:
                    try:
                        cmd = self._q.get_nowait()
                    except queue.Empty:
                        break
                    if cmd[0] == "torque":
                        val = 1 if cmd[2] else 0
                        for sid in cmd[1]:
                            handler.write1ByteTxRx(sid, TORQUE_REG, val)
                    elif cmd[0] == "write":
                        for sid, pos in cmd[1].items():
                            handler.WritePosEx(sid, pos, SPEED, ACC, TORQUE_VAL)
                        with self._lock:
                            self._positions.update(cmd[1])

                for sid in ALL_SERVOS:
                    pos, _, result, _ = handler.ReadPosSpeed(sid)
                    if result == COMM_SUCCESS:
                        with self._lock:
                            self._positions[sid] = pos

                rem = interval - (time.monotonic() - t0)
                if rem > 0:
                    time.sleep(rem)
        finally:
            for sid in ALL_SERVOS:
                handler.write1ByteTxRx(sid, TORQUE_REG, 0)
            port.closePort()


# ── GUI ────────────────────────────────────────────────────────────────────────

def build_gui(thread: HandThread) -> None:

    # ── Load calibration ───────────────────────────────────────────────────────
    def empty_calib():
        return {"distal": {"ext": {}, "flex": {}},
                "corners": {k: {} for k in CORNER_KEYS}}

    calib_data = {f: empty_calib() for f in FINGERS}

    if os.path.exists(CALIB_FILE):
        with open(CALIB_FILE, "rb") as fh:
            stored = pickle.load(fh)
        for f in FINGERS:
            if f in stored:
                d = stored[f]
                calib_data[f]["distal"]  = d.get("distal",  {"ext": {}, "flex": {}})
                calib_data[f]["corners"] = d.get("corners", {k: {} for k in CORNER_KEYS})
        print(f"Loaded {CALIB_FILE}")

    slider_state = {f: {"dist": 0.0, "prox": 0.0, "abd": 0.5} for f in FINGERS}
    active    = {"finger": FINGERS[0]}
    suppress  = {"flag": False}   # suppress slider callbacks during tab switch

    # ── Figure skeleton ────────────────────────────────────────────────────────
    fig = plt.figure(figsize=(13, 8))
    fig.patch.set_facecolor("#eeeeee")
    fig.suptitle("HAND — Position Calibration & Control",
                 fontsize=13, fontweight="bold", y=0.979)

    # status bar
    ax_st = fig.add_axes([0.03, 0.012, 0.94, 0.042])
    ax_st.set_axis_off()
    ax_st.patch.set_facecolor("#fafafa"); ax_st.patch.set_visible(True)
    st_txt = ax_st.text(0.01, 0.5, "Connecting…", va="center", ha="left",
                         fontsize=9, color="gray", transform=ax_st.transAxes)

    def set_status(msg: str, color: str = "#222222") -> None:
        st_txt.set_text(msg); st_txt.set_color(color)
        fig.canvas.draw_idle()

    # ── Tab buttons ────────────────────────────────────────────────────────────
    TAB_W, TAB_H, TAB_Y, TAB_GAP = 0.115, 0.046, 0.930, 0.008
    tab_btns: dict[str, Button] = {}

    for i, f in enumerate(FINGERS):
        hdr, bg = FINGER_COLOR[f]
        ax_t = fig.add_axes([0.03 + i * (TAB_W + TAB_GAP), TAB_Y, TAB_W, TAB_H])
        btn  = Button(ax_t, f.upper(), color=bg, hovercolor=hdr)
        btn.label.set_fontsize(10)
        tab_btns[f] = btn

    def apply_tab_style(finger: str) -> None:
        for f, btn in tab_btns.items():
            hdr, bg = FINGER_COLOR[f]
            if f == finger:
                btn.ax.set_facecolor(hdr)
                btn.label.set_color("white")
                btn.label.set_fontweight("bold")
            else:
                btn.ax.set_facecolor(bg)
                btn.label.set_color(hdr)
                btn.label.set_fontweight("normal")

    # ── Live readout ───────────────────────────────────────────────────────────
    ax_live = fig.add_axes([0.03, 0.876, 0.44, 0.048])
    ax_live.set_axis_off()
    ax_live.patch.set_facecolor("#e3f2fd"); ax_live.patch.set_visible(True)
    live_txt = ax_live.text(0.02, 0.5, "LIVE  —", va="center", ha="left",
                             fontsize=10, family="monospace",
                             transform=ax_live.transAxes)

    # ── Layout constants ───────────────────────────────────────────────────────
    BTN_H = 0.053
    Y_TOP = 0.862
    LX, LW = 0.03, 0.44
    RX, RW = 0.54, 0.43
    REC_W, VAL_W, GAP = 0.112, 0.108, 0.007
    ROW_H = BTN_H + 0.007

    # ── Left panel header ──────────────────────────────────────────────────────
    ax_lh = fig.add_axes([LX, Y_TOP, LW, 0.038])
    ax_lh.set_axis_off()
    ax_lh.patch.set_visible(True)
    lh_txt = ax_lh.text(0.5, 0.5, "CALIBRATION — torque OFF, move finger freely",
                         ha="center", va="center", fontsize=9, fontweight="bold",
                         color="white", transform=ax_lh.transAxes)

    def val_box(x: float, y: float, w: float, h: float, txt: str):
        ax = fig.add_axes([x, y, w, h])
        ax.set_axis_off()
        ax.patch.set_facecolor("#f5f5f5"); ax.patch.set_visible(True)
        return ax.text(0.5, 0.5, txt, va="center", ha="center", fontsize=8.5,
                       family="monospace", transform=ax.transAxes)

    def fmt_d(d: dict, sid: int) -> str:
        return f"s{sid}:{d[sid]}" if sid in d else f"s{sid}:—"

    def fmt_pa(d: dict, sids: list[int]) -> str:
        return "  ".join(f"s{s}:{d[s]}" if s in d else f"s{s}:—" for s in sids)

    # ── Distal section ─────────────────────────────────────────────────────────
    y = Y_TOP - 0.030
    ax_dsec = fig.add_axes([LX, y, LW, 0.022])
    ax_dsec.set_axis_off()
    dsec_txt = ax_dsec.text(0.0, 0.5, "", va="center", fontsize=8.5,
                             color="#444", fontweight="bold",
                             transform=ax_dsec.transAxes)

    distal_vtxt: dict[str, object] = {}
    d_btns = []

    for i, (key, label, color) in enumerate([
        ("ext",  "Rec EXTENDED", "#bbdefb"),
        ("flex", "Rec FLEXED",   "#64b5f6"),
    ]):
        ry = y - (i + 1) * ROW_H
        ax_b = fig.add_axes([LX, ry, REC_W, BTN_H])
        btn  = Button(ax_b, label, color=color, hovercolor="#1976d2")
        btn.label.set_fontsize(8); btn.label.set_color("#0d47a1")
        vt = val_box(LX + REC_W + GAP, ry, VAL_W, BTN_H, "—")
        distal_vtxt[key] = vt

        def _rec_dist(_, k=key, vt=vt):
            f   = active["finger"]
            sid = FINGER_CFG[f]["distal"]
            pos = thread.get_positions()
            if sid not in pos:
                set_status(f"Cannot read servo {sid}", "red"); return
            calib_data[f]["distal"][k] = {sid: pos[sid]}
            vt.set_text(fmt_d({sid: pos[sid]}, sid))
            set_status(f"[{f.upper()}] Distal {k} → s{sid}:{pos[sid]}", "#0d47a1")

        btn.on_clicked(_rec_dist)
        d_btns.append(btn)

    # ── Corners section ────────────────────────────────────────────────────────
    y_cs = y - 3 * ROW_H - 0.016
    ax_csec = fig.add_axes([LX, y_cs, LW, 0.022])
    ax_csec.set_axis_off()
    csec_txt = ax_csec.text(0.0, 0.5, "", va="center", fontsize=8.5,
                             color="#444", fontweight="bold",
                             transform=ax_csec.transAxes)

    corner_colors = {
        "ext_left":  "#c8e6c9", "ext_right": "#81c784",
        "flex_left": "#fff9c4", "flex_right": "#fff176",
    }
    corner_vtxt: dict[str, object] = {}
    c_btns = []

    for i, ckey in enumerate(CORNER_KEYS):
        ry = y_cs - (i + 1) * ROW_H
        ax_b = fig.add_axes([LX, ry, REC_W, BTN_H])
        btn  = Button(ax_b, "Record", color=corner_colors[ckey], hovercolor="#4caf50")
        btn.label.set_fontsize(8)
        ax_lbl = fig.add_axes([LX + REC_W + GAP, ry, 0.160, BTN_H])
        ax_lbl.set_axis_off()
        ax_lbl.text(0.02, 0.5, CORNER_LABEL[ckey], va="center", fontsize=7.5,
                    transform=ax_lbl.transAxes)
        vt = val_box(LX + REC_W + GAP + 0.160 + GAP, ry, VAL_W, BTN_H, "—")
        corner_vtxt[ckey] = vt

        def _rec_corner(_, k=ckey, vt=vt):
            f    = active["finger"]
            sids = FINGER_CFG[f]["prox_abd"]
            pos  = thread.get_positions()
            miss = [s for s in sids if s not in pos]
            if miss:
                set_status(f"Cannot read servo(s) {miss}", "red"); return
            calib_data[f]["corners"][k] = {s: pos[s] for s in sids}
            vt.set_text(fmt_pa(calib_data[f]["corners"][k], sids))
            set_status(
                f"[{f.upper()}] {CORNER_LABEL[k]} → "
                f"{fmt_pa(calib_data[f]['corners'][k], sids)}", "#1b5e20"
            )

        btn.on_clicked(_rec_corner)
        c_btns.append(btn)

    # ── Save / Load ────────────────────────────────────────────────────────────
    y_sl = y_cs - 5 * ROW_H - 0.014
    ax_sv = fig.add_axes([LX,          y_sl, 0.10, BTN_H])
    ax_ld = fig.add_axes([LX + 0.113,  y_sl, 0.10, BTN_H])
    btn_sv = Button(ax_sv, "Save", color="#ff8a65", hovercolor="#f4511e")
    btn_ld = Button(ax_ld, "Load", color="#80cbc4", hovercolor="#00897b")
    btn_sv.label.set_fontweight("bold")
    btn_ld.label.set_fontweight("bold")

    def _save(_):
        existing: dict = {}
        if os.path.exists(CALIB_FILE):
            with open(CALIB_FILE, "rb") as fh:
                existing = pickle.load(fh)
        for f in FINGERS:
            existing[f] = {"distal": calib_data[f]["distal"],
                           "corners": calib_data[f]["corners"]}
        with open(CALIB_FILE, "wb") as fh:
            pickle.dump(existing, fh)
        set_status(f"Saved all fingers to {CALIB_FILE}", "#2e7d32")

    def _load(_):
        if not os.path.exists(CALIB_FILE):
            set_status("File not found", "red"); return
        with open(CALIB_FILE, "rb") as fh:
            stored = pickle.load(fh)
        for f in FINGERS:
            if f in stored:
                d = stored[f]
                calib_data[f]["distal"]  = d.get("distal",  {"ext": {}, "flex": {}})
                calib_data[f]["corners"] = d.get("corners", {k: {} for k in CORNER_KEYS})
        refresh_calib_display()
        set_status(f"Loaded from {CALIB_FILE}", "#2e7d32")

    btn_sv.on_clicked(_save)
    btn_ld.on_clicked(_load)

    # ── Right panel: Control ───────────────────────────────────────────────────
    ax_rh = fig.add_axes([RX, Y_TOP, RW, 0.038])
    ax_rh.set_axis_off()
    ax_rh.patch.set_facecolor("#4a148c"); ax_rh.patch.set_visible(True)
    ax_rh.text(0.5, 0.5, "CONTROL", ha="center", va="center",
               fontsize=9.5, fontweight="bold", color="white",
               transform=ax_rh.transAxes)

    ty = Y_TOP - BTN_H - 0.012
    ax_ton  = fig.add_axes([RX,          ty, 0.105, BTN_H])
    ax_toff = fig.add_axes([RX + 0.115,  ty, 0.105, BTN_H])
    btn_ton  = Button(ax_ton,  "Torque ON",  color="#a5d6a7", hovercolor="#43a047")
    btn_toff = Button(ax_toff, "Torque OFF", color="#ef9a9a", hovercolor="#e53935")
    btn_ton.label.set_fontsize(8); btn_toff.label.set_fontsize(8)

    btn_ton.on_clicked(lambda _: (
        thread.set_torque(FINGER_CFG[active["finger"]]["all"], True),
        set_status(f"[{active['finger'].upper()}] Torque ON", "#2e7d32")
    ))
    btn_toff.on_clicked(lambda _: (
        thread.set_torque(FINGER_CFG[active["finger"]]["all"], False),
        set_status(f"[{active['finger'].upper()}] Torque OFF", "#b71c1c")
    ))

    SL_Y  = ty - 0.065
    SL_H  = 0.038
    SL_GAP = 0.090
    SL_W  = RW - 0.04

    ax_sd = fig.add_axes([RX + 0.02, SL_Y,               SL_W, SL_H])
    ax_sp = fig.add_axes([RX + 0.02, SL_Y - SL_GAP,      SL_W, SL_H])
    ax_sa = fig.add_axes([RX + 0.02, SL_Y - 2 * SL_GAP,  SL_W, SL_H])
    sl_dist = Slider(ax_sd, "Distal", 0.0, 1.0, valinit=0.0, valstep=0.01, color="#90caf9")
    sl_prox = Slider(ax_sp, "Prox",   0.0, 1.0, valinit=0.0, valstep=0.01, color="#a5d6a7")
    sl_abd  = Slider(ax_sa, "Abd",    0.0, 1.0, valinit=0.5, valstep=0.01, color="#fff176")
    for sl in [sl_dist, sl_prox, sl_abd]:
        sl.label.set_fontsize(9); sl.valtext.set_fontsize(9)
    ax_sa.text(1.02, 0.5, "0=left  1=right", va="center", fontsize=7.5,
               color="#666", transform=ax_sa.transAxes)

    tgt_y = SL_Y - 3 * SL_GAP - 0.008
    ax_tgt = fig.add_axes([RX, tgt_y, RW, BTN_H])
    ax_tgt.set_axis_off()
    ax_tgt.patch.set_facecolor("#f5f5f5"); ax_tgt.patch.set_visible(True)
    tgt_txt = ax_tgt.text(0.5, 0.5, "target: —", va="center", ha="center",
                           fontsize=9, family="monospace", transform=ax_tgt.transAxes)

    def calib_ok(f: str) -> bool:
        cd = calib_data[f]
        return (
            all(cd["corners"].get(k) for k in CORNER_KEYS) and
            cd["distal"].get("ext") and cd["distal"].get("flex")
        )

    def compute_targets(f: str) -> dict[int, int] | None:
        if not calib_ok(f): return None
        cfg  = FINGER_CFG[f]
        cd   = calib_data[f]
        t    = bilinear(cd["corners"], sl_prox.val, sl_abd.val)
        dsid = cfg["distal"]
        t[dsid] = lerp(cd["distal"]["ext"][dsid], cd["distal"]["flex"][dsid], sl_dist.val)
        return t

    def refresh_target() -> None:
        f = active["finger"]
        t = compute_targets(f)
        if t is None:
            tgt_txt.set_text("target: calibration incomplete")
        else:
            parts = "  ".join(f"s{k}:{v}" for k, v in sorted(t.items()))
            tgt_txt.set_text(f"target  {parts}")
        fig.canvas.draw_idle()

    def on_slider(_):
        if suppress["flag"]: return
        f = active["finger"]
        slider_state[f].update(dist=sl_dist.val, prox=sl_prox.val, abd=sl_abd.val)
        refresh_target()

    for sl in [sl_dist, sl_prox, sl_abd]:
        sl.on_changed(on_slider)

    send_y = tgt_y - BTN_H - 0.012
    ax_send = fig.add_axes([RX + RW * 0.2, send_y, RW * 0.6, BTN_H])
    btn_send = Button(ax_send, "Send to Servos", color="#ce93d8", hovercolor="#8e24aa")
    btn_send.label.set_fontsize(10); btn_send.label.set_fontweight("bold")

    def _send(_):
        f = active["finger"]
        t = compute_targets(f)
        if t is None:
            set_status(f"[{f.upper()}] Calibration incomplete", "red"); return
        thread.write_pos(t)
        parts = "  ".join(f"s{k}:{v}" for k, v in sorted(t.items()))
        set_status(f"[{f.upper()}] Sent  {parts}", "#4a148c")

    btn_send.on_clicked(_send)

    # ── Tab switching ──────────────────────────────────────────────────────────

    def refresh_calib_display() -> None:
        f    = active["finger"]
        cfg  = FINGER_CFG[f]
        dsid = cfg["distal"]
        sids = cfg["prox_abd"]
        hdr, _ = FINGER_COLOR[f]

        ax_lh.set_facecolor(hdr)
        dsec_txt.set_text(f"Distal — servo {dsid}")
        csec_txt.set_text(
            f"Prox + Abd corners — servos {sids}   (bilinear interpolation)"
        )
        cd = calib_data[f]
        distal_vtxt["ext"].set_text(fmt_d(cd["distal"].get("ext",  {}), dsid))
        distal_vtxt["flex"].set_text(fmt_d(cd["distal"].get("flex", {}), dsid))
        for ckey in CORNER_KEYS:
            corner_vtxt[ckey].set_text(fmt_pa(cd["corners"].get(ckey, {}), sids))

    def switch_finger(finger: str) -> None:
        active["finger"] = finger
        apply_tab_style(finger)
        refresh_calib_display()
        suppress["flag"] = True
        sl_dist.set_val(slider_state[finger]["dist"])
        sl_prox.set_val(slider_state[finger]["prox"])
        sl_abd.set_val(slider_state[finger]["abd"])
        suppress["flag"] = False
        refresh_target()
        set_status(f"Switched to {finger.upper()}", FINGER_COLOR[finger][0])

    for f in FINGERS:
        tab_btns[f].on_clicked(lambda _, finger=f: switch_finger(finger))

    # ── Periodic timer ─────────────────────────────────────────────────────────
    def tick() -> None:
        f   = active["finger"]
        pos = thread.get_positions()
        parts = "  ".join(f"s{s}:{pos.get(s,'—')}" for s in FINGER_CFG[f]["all"])
        live_txt.set_text(f"LIVE [{f.upper()}]  {parts}")
        if not thread.connected and thread.error_msg:
            set_status(thread.error_msg, "red")
        elif thread.connected and st_txt.get_text() == "Connecting…":
            set_status("Connected — torque OFF, move fingers freely", "#2e7d32")
        fig.canvas.draw_idle()

    timer = fig.canvas.new_timer(interval=50)
    timer.add_callback(tick)
    timer.start()

    fig._widgets = (
        list(tab_btns.values()) + d_btns + c_btns +
        [btn_sv, btn_ld, btn_ton, btn_toff, btn_send,
         sl_dist, sl_prox, sl_abd]
    )
    fig._timer = timer

    switch_finger("index")
    plt.show()


def main() -> None:
    thread = HandThread()
    thread.start()
    time.sleep(0.4)
    if thread.error_msg:
        print(f"Warning: {thread.error_msg}")
    build_gui(thread)


if __name__ == "__main__":
    main()
