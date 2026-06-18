#!/usr/bin/env python
"""
16-button servo control GUI for daisy-chained FTServo (HLS/STS/SMS).

Each button toggles the servo with that ID between position 0 and 4095.
Button turns green when the servo is sent to 4095, grey when sent to 0.

    pipenv run python servo_buttons_gui.py
"""

import os
import sys
import queue
import threading
import time

import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.widgets import Button, Slider

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "FTServo_Python"))

from scservo_sdk import PortHandler, hls, COMM_SUCCESS

# ── Configuration ──────────────────────────────────────────────────────────────
SERIAL_PORT  = "/dev/cu.usbmodem5B140288021"
BAUD_RATE    = 1_000_000
NUM_SERVOS   = 12
SPEED        = 100
ACC          = 50
TORQUE       = 500
POS_OFF           = 0       # 0
POS_QUARTER       = 1024    # 1/4
POS_ON            = 2047    # center
POS_THREE_QUARTER = 3072    # 3/4
POS_MAX           = 4095    # max
PID_P_REG    = 21
PID_I_REG    = 22
PID_D_REG    = 23
# ──────────────────────────────────────────────────────────────────────────────

COLOR_ON    = "#4caf50"
COLOR_OFF   = "#e0e0e0"
COLOR_ERR   = "#ef5350"
COLOR_BUSY  = "#bdbdbd"

POS_COLORS = {
    POS_OFF:           "#e0e0e0",  # grey
    POS_QUARTER:       "#fff176",  # yellow
    POS_ON:            "#4caf50",  # green
    POS_THREE_QUARTER: "#ffb74d",  # orange
    POS_MAX:           "#ce93d8",  # purple
}


class ServoThread(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self._queue: queue.Queue = queue.Queue()
        self.connected = False
        self.error_msg = ""

    def move(self, servo_id: int, position: int, callback=None, torque: int = TORQUE):
        self._queue.put(('write', servo_id, position, callback, torque))

    def read_pid(self, servo_id: int, callback):
        self._queue.put(('read_pid', servo_id, callback))

    def read_pos(self, servo_id: int, callback):
        self._queue.put(('read_pos', servo_id, callback))

    def run(self):
        port    = PortHandler(SERIAL_PORT)
        handler = hls(port)

        if not port.openPort():
            self.error_msg = f"Cannot open {SERIAL_PORT}"
            return
        if not port.setBaudRate(BAUD_RATE):
            self.error_msg = f"Cannot set baud rate {BAUD_RATE}"
            port.closePort()
            return

        self.connected = True

        try:
            while True:
                item = self._queue.get()
                if item[0] == 'write':
                    _, servo_id, position, callback, torque = item
                    result, error = handler.WritePosEx(servo_id, position, SPEED, ACC, torque)
                    ok = result == COMM_SUCCESS and not error
                    if callback:
                        callback(ok, handler.getTxRxResult(result) if not ok else "")
                elif item[0] == 'read_pos':
                    _, servo_id, callback = item
                    pos, _, result, _ = handler.ReadPosSpeed(servo_id)
                    if result == COMM_SUCCESS:
                        callback(pos)
                elif item[0] == 'read_pid':
                    _, servo_id, callback = item
                    pid = {}
                    for name, reg in (('P', PID_P_REG), ('I', PID_I_REG), ('D', PID_D_REG)):
                        val, result, _ = handler.read1ByteTxRx(servo_id, reg)
                        pid[name] = val if result == COMM_SUCCESS else '?'
                    callback(pid)
        finally:
            port.closePort()


def build_gui(thread: ServoThread) -> None:
    import math
    COLS = 4
    ROWS = math.ceil(NUM_SERVOS / COLS)

    fig, ax_main = plt.subplots(figsize=(9, 7))
    fig.patch.set_facecolor("#f5f5f5")
    ax_main.set_visible(False)
    fig.suptitle(f"FTServo — {NUM_SERVOS} Servo Control", fontsize=14, fontweight="bold", y=0.97)

    states      = {sid: POS_OFF for sid in range(1, NUM_SERVOS + 1)}
    header_axes = {}
    labels      = {}
    pos_labels  = {}
    pid_labels  = {}

    BTN_W, BTN_H = 0.19, 0.19
    PAD_X, PAD_Y = 0.04, 0.03
    LEFT   = 0.07
    BOTTOM = 0.17

    # 5 buttons evenly spaced: 0, 1/4, center, 3/4, max
    _BW = 0.172  # button width
    _BG = 0.010  # gap
    _BY, _BH = 0.01, 0.07

    reset_ax   = fig.add_axes([0.050,              _BY, _BW, _BH])
    quarter_ax = fig.add_axes([0.050 + 1*(_BW+_BG), _BY, _BW, _BH])
    center_ax  = fig.add_axes([0.050 + 2*(_BW+_BG), _BY, _BW, _BH])
    tquart_ax  = fig.add_axes([0.050 + 3*(_BW+_BG), _BY, _BW, _BH])
    max_ax     = fig.add_axes([0.050 + 4*(_BW+_BG), _BY, _BW, _BH])

    reset_btn   = Button(reset_ax,   "Reset → 0",       color="#ef9a9a", hovercolor="#e57373")
    quarter_btn = Button(quarter_ax, f"¼ → {POS_QUARTER}", color="#fff9c4", hovercolor="#fff176")
    center_btn  = Button(center_ax,  f"½ → {POS_ON}",   color="#90caf9", hovercolor="#64b5f6")
    tquart_btn  = Button(tquart_ax,  f"¾ → {POS_THREE_QUARTER}", color="#ffe0b2", hovercolor="#ffb74d")
    max_btn     = Button(max_ax,     "Max → 4095",       color="#e1bee7", hovercolor="#ce93d8")

    torque_ax = fig.add_axes([0.15, 0.09, 0.70, 0.030])
    torque_slider = Slider(torque_ax, "Torque %", 0, 100, valinit=10, valstep=1, color="#90caf9")

    status_ax = fig.add_axes([0.05, 0.13, 0.90, 0.035])
    status_ax.set_axis_off()
    status_text = status_ax.text(
        0.5, 0.5, "Ready", ha="center", va="center",
        fontsize=10, color="gray", transform=status_ax.transAxes,
    )

    def set_status(msg: str, color: str = "gray"):
        status_text.set_text(msg)
        status_text.set_color(color)
        fig.canvas.draw_idle()

    def send_all(target_pos: int, skip_if: int, done_msg: str):
        pending = [sid for sid in range(1, NUM_SERVOS + 1) if states[sid] != target_pos]
        if not pending:
            set_status(f"All servos already at {skip_if}", "gray")
            return
        set_status(f"Sending {len(pending)} servo(s) → {target_pos}…", "gray")
        remaining = [len(pending)]
        color = POS_COLORS.get(target_pos, COLOR_ON)

        def make_cb(sid):
            def callback(ok: bool, _: str):
                if ok:
                    states[sid] = target_pos
                    header_axes[sid].patch.set_facecolor(color)
                    labels[sid].set_text(f"Servo {sid}\n{target_pos}")
                else:
                    header_axes[sid].patch.set_facecolor(COLOR_ERR)
                    labels[sid].set_text(f"Servo {sid}\nERR")
                remaining[0] -= 1
                if remaining[0] == 0:
                    set_status(done_msg)
                fig.canvas.draw_idle()
            return callback

        for sid in pending:
            header_axes[sid].patch.set_facecolor(COLOR_BUSY)
            labels[sid].set_text(f"Servo {sid}\n…")
            thread.move(sid, target_pos, make_cb(sid), torque=int(torque_slider.val * 10))
        fig.canvas.draw_idle()

    reset_btn.on_clicked(  lambda _: send_all(POS_OFF,           POS_OFF,           "All servos at 0"))
    quarter_btn.on_clicked(lambda _: send_all(POS_QUARTER,       POS_QUARTER,       f"All servos at {POS_QUARTER}"))
    center_btn.on_clicked( lambda _: send_all(POS_ON,            POS_ON,            f"All servos at {POS_ON}"))
    tquart_btn.on_clicked( lambda _: send_all(POS_THREE_QUARTER, POS_THREE_QUARTER, f"All servos at {POS_THREE_QUARTER}"))
    max_btn.on_clicked(    lambda _: send_all(POS_MAX,           POS_MAX,           "All servos at 4095"))

    SMALL_BTNS = [
        (POS_OFF,           "0", "#e0e0e0", "#bdbdbd"),
        (POS_QUARTER,       "¼", "#fff9c4", "#fff176"),
        (POS_ON,            "½", "#a5d6a7", "#4caf50"),
        (POS_THREE_QUARTER, "¾", "#ffe0b2", "#ffb74d"),
        (POS_MAX,           "1", "#e1bee7", "#ce93d8"),
    ]
    SMALL_BH   = 0.038
    SMALL_BGAP = 0.005
    HEADER_H   = BTN_H - SMALL_BH - SMALL_BGAP
    SMALL_BW   = (BTN_W - 4 * 0.003) / 5
    SMALL_XGAP = 0.003

    def make_pos_click(sid, pos):
        def on_click(_event):
            header_axes[sid].patch.set_facecolor(COLOR_BUSY)
            labels[sid].set_text(f"Servo {sid}\n…")
            set_status(f"Sending servo {sid} → {pos}")
            fig.canvas.draw_idle()

            def callback(ok: bool, err_msg: str):
                if ok:
                    states[sid] = pos
                    header_axes[sid].patch.set_facecolor(POS_COLORS.get(pos, COLOR_ON))
                    labels[sid].set_text(f"Servo {sid}\n{pos}")
                    set_status(f"Servo {sid} → {pos}")
                else:
                    header_axes[sid].patch.set_facecolor(COLOR_ERR)
                    labels[sid].set_text(f"Servo {sid}\nERR")
                    set_status(f"Servo {sid} error: {err_msg}", "red")
                fig.canvas.draw_idle()

            thread.move(sid, pos, callback, torque=int(torque_slider.val * 10))
        return on_click

    all_small_btns = []

    for idx in range(NUM_SERVOS):
        sid = idx + 1
        row = ROWS - 1 - (idx // COLS)
        col = idx % COLS

        x = LEFT   + col * (BTN_W + PAD_X)
        y = BOTTOM + row * (BTN_H + PAD_Y)

        # Colored header: shows servo ID, position, PID
        hax = fig.add_axes([x, y + SMALL_BH + SMALL_BGAP, BTN_W, HEADER_H])
        hax.set_axis_off()
        hax.patch.set_facecolor(COLOR_OFF)
        header_axes[sid] = hax

        lbl = hax.text(
            0.5, 0.78, f"Servo {sid}\n{POS_OFF}",
            ha="center", va="center", fontsize=9,
            transform=hax.transAxes,
        )
        labels[sid] = lbl

        pos_lbl = hax.text(
            0.5, 0.47, "pos: —",
            ha="center", va="center", fontsize=7.5, color="#1565c0",
            transform=hax.transAxes,
        )
        pos_labels[sid] = pos_lbl

        pid_lbl = hax.text(
            0.5, 0.15, "P=?  I=?  D=?",
            ha="center", va="center", fontsize=6.5, color="dimgray",
            transform=hax.transAxes,
        )
        pid_labels[sid] = pid_lbl

        # 5 small position buttons along the bottom of the cell
        for i, (pos, label, clr, hover) in enumerate(SMALL_BTNS):
            sbx = x + i * (SMALL_BW + SMALL_XGAP)
            sax = fig.add_axes([sbx, y, SMALL_BW, SMALL_BH])
            sbtn = Button(sax, label, color=clr, hovercolor=hover)
            sbtn.label.set_fontsize(8)
            sbtn.on_clicked(make_pos_click(sid, pos))
            all_small_btns.append(sbtn)

    def make_pid_cb(sid):
        def callback(pid: dict):
            pid_labels[sid].set_text(
                f"P={pid['P']}  I={pid['I']}  D={pid['D']}"
            )
            fig.canvas.draw_idle()
        return callback

    for sid in range(1, NUM_SERVOS + 1):
        thread.read_pid(sid, make_pid_cb(sid))

    def make_pos_cb(sid):
        def callback(pos: int):
            pos_labels[sid].set_text(f"pos: {pos}")
            fig.canvas.draw_idle()
        return callback

    def poll_positions():
        for sid in range(1, NUM_SERVOS + 1):
            thread.read_pos(sid, make_pos_cb(sid))

    pos_timer = fig.canvas.new_timer(interval=400)
    pos_timer.add_callback(poll_positions)
    pos_timer.start()

    if thread.error_msg:
        set_status(thread.error_msg, "red")

    # keep widget refs alive
    fig._header_axes  = header_axes
    fig._pos_labels   = pos_labels
    fig._pid_labels   = pid_labels
    fig._small_btns   = all_small_btns
    fig._global_btns  = [reset_btn, quarter_btn, center_btn, tquart_btn, max_btn]
    fig._torque_slider = torque_slider
    fig._pos_timer    = pos_timer

    plt.show()


def main():
    thread = ServoThread()
    thread.start()
    time.sleep(0.5)

    build_gui(thread)


if __name__ == "__main__":
    main()
