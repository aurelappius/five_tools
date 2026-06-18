#!/usr/bin/env python
"""
Live servo GUI: real-time position & current plots + position slider.

    pipenv run python servo_gui.py
"""

import os
import sys
import time
import threading
import queue
from collections import deque

# Use the local FTServo_Python SDK which includes the hls handler
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "FTServo_Python"))

import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button, TextBox

from scservo_sdk import (
    PortHandler, hls, COMM_SUCCESS,
    SMS_STS_PRESENT_CURRENT_L,
)

# PID gain registers (1-byte EPROM, HLS register map)
SMS_STS_P_COEF = 21
SMS_STS_D_COEF = 22
SMS_STS_I_COEF = 23

# SRAM registers
SMS_STS_TORQUE_ENABLE    = 40
SMS_STS_GOAL_POSITION_L  = 42
SMS_STS_MODE             = 33

# ── Configuration ──────────────────────────────────────────────────────────────
SERIAL_PORT  = "/dev/cu.usbmodem5B140288021"
BAUD_RATE    = 1_000_000
SERVO_ID     = 1
SPEED        = 100
ACC          = 50
TORQUE       = 500   # HLS goal torque limit (0–1000)
HISTORY_LEN  = 200   # samples kept in rolling window
POLL_HZ      = 20    # read rate (Hz)
# ──────────────────────────────────────────────────────────────────────────────


class ServoThread(threading.Thread):
    """Background thread: owns the serial port, polls state, accepts commands."""

    def __init__(self):
        super().__init__(daemon=True)
        self._cmd_queue: queue.Queue[int] = queue.Queue()
        self._pid_queue: queue.Queue[tuple] = queue.Queue()
        self._lock = threading.Lock()

        self.times:    deque[float] = deque(maxlen=HISTORY_LEN)
        self.positions: deque[int]  = deque(maxlen=HISTORY_LEN)
        self.currents:  deque[float] = deque(maxlen=HISTORY_LEN)

        self.connected = False
        self.error_msg = ""
        self.pid: dict | None = None  # set after connect: {"P": int, "I": int, "D": int}

    def send_position(self, position: int) -> None:
        self._cmd_queue.put(position)

    def write_pid(self, p: int, i: int, d: int) -> None:
        self._pid_queue.put((p, i, d))

    def get_data(self):
        with self._lock:
            return (
                list(self.times),
                list(self.positions),
                list(self.currents),
            )

    def run(self) -> None:
        port = PortHandler(SERIAL_PORT)
        handler = hls(port)

        if not port.openPort():
            self.error_msg = f"Cannot open {SERIAL_PORT}"
            return
        if not port.setBaudRate(BAUD_RATE):
            self.error_msg = f"Cannot set baud rate {BAUD_RATE}"
            port.closePort()
            return

        self.connected = True

        # Read PID gains once from EPROM
        pid = {}
        for name, reg in (("P", SMS_STS_P_COEF), ("D", SMS_STS_D_COEF), ("I", SMS_STS_I_COEF)):
            val, result, _ = handler.read1ByteTxRx(SERVO_ID, reg)
            pid[name] = val if result == COMM_SUCCESS else "?"
        self.pid = pid
        print(f"[thread] PID  P={pid['P']}  D={pid['D']}  I={pid['I']}")

        # Read and print diagnostics
        torque, r, _ = handler.read1ByteTxRx(SERVO_ID, SMS_STS_TORQUE_ENABLE)
        mode,   rm, _ = handler.read1ByteTxRx(SERVO_ID, SMS_STS_MODE)
        print(f"[thread] torque_enable={torque if r == COMM_SUCCESS else 'err'}  "
              f"mode={mode if rm == COMM_SUCCESS else 'err'}  (mode 0=position, 1=wheel)")

        # Enable torque so the servo will actually move
        result, error = handler.write1ByteTxRx(SERVO_ID, SMS_STS_TORQUE_ENABLE, 1)
        if result != COMM_SUCCESS:
            print(f"[thread] torque enable FAILED: {handler.getTxRxResult(result)}")
        else:
            print(f"[thread] torque enabled OK")

        t0 = time.monotonic()
        interval = 1.0 / POLL_HZ

        try:
            while True:
                t_start = time.monotonic()

                # Send any pending position command
                try:
                    target = self._cmd_queue.get_nowait()
                    print(f"[thread] writing position {target}")
                    result, error = handler.WritePosEx(SERVO_ID, target, SPEED, ACC, TORQUE)
                    if result != COMM_SUCCESS:
                        print(f"[thread] WritePosEx comm error: {handler.getTxRxResult(result)}")
                    elif error:
                        print(f"[thread] WritePosEx servo error: {handler.getRxPacketError(error)}")
                    else:
                        print(f"[thread] WritePosEx OK")
                    # Read back goal position and torque enable to verify
                    goal_raw, r, _ = handler.read2ByteTxRx(SERVO_ID, SMS_STS_GOAL_POSITION_L)
                    goal = handler.scs_tohost(goal_raw, 15) if r == COMM_SUCCESS else "err"
                    torque, r2, _ = handler.read1ByteTxRx(SERVO_ID, SMS_STS_TORQUE_ENABLE)
                    torque_str = str(torque) if r2 == COMM_SUCCESS else "err"
                    print(f"[thread] readback  goal_pos={goal}  torque_enable={torque_str}")
                except queue.Empty:
                    pass
                except Exception as e:
                    print(f"[thread] WritePosEx exception: {e}")

                # Write PID if requested
                try:
                    p, i, d = self._pid_queue.get_nowait()
                    print(f"[thread] writing PID  P={p}  I={i}  D={d}")
                    handler.unLockEprom(SERVO_ID)
                    for val, reg in ((p, SMS_STS_P_COEF), (d, SMS_STS_D_COEF), (i, SMS_STS_I_COEF)):
                        result, error = handler.write1ByteTxRx(SERVO_ID, reg, val)
                        if result != COMM_SUCCESS:
                            print(f"[thread] PID write comm error: {handler.getTxRxResult(result)}")
                        elif error:
                            print(f"[thread] PID write servo error: {handler.getRxPacketError(error)}")
                    handler.LockEprom(SERVO_ID)
                    self.pid = {"P": p, "I": i, "D": d}
                    print(f"[thread] PID write OK")
                except queue.Empty:
                    pass
                except Exception as e:
                    print(f"[thread] PID write exception: {e}")

                # Read position & speed
                pos, _, result, _ = handler.ReadPosSpeed(SERVO_ID)
                if result != COMM_SUCCESS:
                    time.sleep(interval)
                    continue

                # Read current
                raw, result, _ = handler.read2ByteTxRx(
                    SERVO_ID, SMS_STS_PRESENT_CURRENT_L
                )
                current_ma = (
                    handler.scs_tohost(raw, 15) * 6.5
                    if result == COMM_SUCCESS
                    else 0.0
                )

                with self._lock:
                    self.times.append(time.monotonic() - t0)
                    self.positions.append(pos)
                    self.currents.append(current_ma)

                elapsed = time.monotonic() - t_start
                sleep_for = interval - elapsed
                if sleep_for > 0:
                    time.sleep(sleep_for)
        finally:
            port.closePort()


def build_gui(servo: ServoThread) -> None:
    fig = plt.figure(figsize=(10, 7))
    fig.suptitle("FTServo Live Monitor", fontsize=13)

    # Leave room at bottom for position row + PID entry row + PID info bar
    plt.subplots_adjust(left=0.1, right=0.97, top=0.93, bottom=0.42, hspace=0.4)

    ax_pos = fig.add_subplot(2, 1, 1)
    ax_cur = fig.add_subplot(2, 1, 2)

    ax_pos.set_ylabel("Position (steps)")
    ax_pos.set_ylim(-100, 4200)
    ax_pos.set_xlabel("Time (s)")
    ax_pos.grid(True, alpha=0.3)

    ax_cur.set_ylabel("Current (mA)")
    ax_cur.set_xlabel("Time (s)")
    ax_cur.grid(True, alpha=0.3)

    (line_pos,) = ax_pos.plot([], [], color="#1f77b4", linewidth=1.5)
    (line_cur,) = ax_cur.plot([], [], color="#d62728", linewidth=1.5)
    target_line = ax_pos.axhline(y=2048, color="orange", linestyle="--",
                                  linewidth=1, label="Target")
    ax_pos.legend(loc="upper right", fontsize=8)

    status_text = ax_pos.text(
        0.01, 0.95, "", transform=ax_pos.transAxes,
        fontsize=8, verticalalignment="top", color="gray"
    )

    # ── PID current values bar (updated dynamically in tick) ─────────────────
    pid_bar = fig.text(0.5, 0.06, "", ha="center", va="center",
                       fontsize=10, family="monospace",
                       bbox=dict(boxstyle="round,pad=0.4",
                                 facecolor="#f5f5f5", edgecolor="#cccccc"))

    # ── PID entry row ─────────────────────────────────────────────────────────
    ax_tb_p = fig.add_axes([0.18, 0.21, 0.10, 0.045])
    ax_tb_i = fig.add_axes([0.40, 0.21, 0.10, 0.045])
    ax_tb_d = fig.add_axes([0.62, 0.21, 0.10, 0.045])

    pid0 = servo.pid or {}
    tb_p = TextBox(ax_tb_p, "P ", initial=str(pid0.get("P", "")))
    tb_i = TextBox(ax_tb_i, "I ", initial=str(pid0.get("I", "")))
    tb_d = TextBox(ax_tb_d, "D ", initial=str(pid0.get("D", "")))

    ax_pid_btn = fig.add_axes([0.77, 0.20, 0.18, 0.06])
    pid_btn = Button(ax_pid_btn, "Set PID", color="#fff3e0", hovercolor="#ffe0b2")

    def on_set_pid(_):
        try:
            p = int(tb_p.text)
            i = int(tb_i.text)
            d = int(tb_d.text)
        except ValueError:
            print("Set PID: invalid input — P, I, D must be integers 0–255")
            return
        if not all(0 <= v <= 255 for v in (p, i, d)):
            print(f"Set PID: values out of range (got P={p} I={i} D={d}, must be 0–255)")
            return
        print(f"Set PID pressed → P={p}  I={i}  D={d}")
        servo.write_pid(p, i, d)

    pid_btn.on_clicked(on_set_pid)

    # ── Position slider row ───────────────────────────────────────────────────
    ax_slider = fig.add_axes([0.1, 0.32, 0.65, 0.045])
    slider = Slider(ax_slider, "Target position", 0, 4095,
                    valinit=2048, valstep=1, color="#1f77b4")

    def on_slider_change(val):
        target_line.set_ydata([int(val), int(val)])
        fig.canvas.draw_idle()

    slider.on_changed(on_slider_change)

    ax_btn = fig.add_axes([0.8, 0.31, 0.15, 0.06])
    btn = Button(ax_btn, "Send", color="#e8f4e8", hovercolor="#b6dfb6")

    def on_send(_event):
        target = int(slider.val)
        print(f"Send button pressed → target position {target}")
        servo.send_position(target)

    btn.on_clicked(on_send)

    # Keep widget references alive on the figure to prevent garbage collection
    fig._widgets = [slider, btn, tb_p, tb_i, tb_d, pid_btn]

    # ── Periodic update via canvas timer (doesn't interfere with click events)
    def tick():
        if not servo.connected and servo.error_msg:
            status_text.set_text(servo.error_msg)
            status_text.set_color("red")
            fig.canvas.draw_idle()
            return

        times, positions, currents = servo.get_data()
        if not times:
            return

        line_pos.set_data(times, positions)
        line_cur.set_data(times, currents)

        x_min = max(0, times[-1] - 10)
        x_max = times[-1] + 0.5
        ax_pos.set_xlim(x_min, x_max)
        ax_cur.set_xlim(x_min, x_max)

        if currents:
            c_min, c_max = min(currents), max(currents)
            margin = max(50, (c_max - c_min) * 0.15)
            ax_cur.set_ylim(c_min - margin, c_max + margin)

        status_text.set_text(
            f"pos={positions[-1]}  cur={currents[-1]:+.0f} mA"
        )
        status_text.set_color("gray")

        pid = servo.pid or {}
        pid_bar.set_text(
            f"Active PID (servo {SERVO_ID})    "
            f"P = {pid.get('P', '?')}    "
            f"I = {pid.get('I', '?')}    "
            f"D = {pid.get('D', '?')}"
        )

        fig.canvas.draw_idle()

    timer = fig.canvas.new_timer(interval=50)
    timer.add_callback(tick)
    timer.start()
    fig._timer = timer  # keep alive

    plt.show()


def main() -> None:
    servo = ServoThread()
    servo.start()

    # Give the thread time to connect and read PID from EPROM
    time.sleep(0.8)
    if servo.error_msg:
        print(f"Error: {servo.error_msg}")
        return

    build_gui(servo)


if __name__ == "__main__":
    main()
