#!/usr/bin/env python3
"""
Live visualizer for the UNO Q effort-assist controller — runs ON THE MAC.

Three-panel dashboard:
  Top:    Raw EMG envelope (from MCU firmware log lines) — the muscle signal
  Middle: Effort level (0–1) from main.py controller
  Bottom: Servo output % and assist %

Data source: `adb shell "TMPDIR=/tmp arduino-app-cli app logs <app> --follow"`
Parses two line formats that coexist in the log:

  MCU firmware (high-rate, ~4 Hz):
    [main] samples=N ADC mean=M min=X max=Y pp=Z | env=E env_peak=EP | effort=F (zone) servo=S% estop=B

  Python main.py status (4 Hz via STATUS_PRINT_INTERVAL_S=0.25):
    samples=N effort=F (zone) assist=A% torque=TNm servo=S% fatigue=FAT estop=B

Usage (on the Mac, with the board connected via USB/adb):
    python visualize_board.py
    python visualize_board.py --app /home/arduino/ArduinoApps/effort_assist

If matplotlib isn't available it falls back to a scrolling terminal display.
"""

import argparse
import queue
import re
import subprocess
import sys
import threading
import time
from collections import deque

# main.py print_status() format
STATUS_RE = re.compile(
    r"effort=(?P<effort>[-\d.]+)\s+\((?P<zone>\w+)\)\s+"
    r"assist=(?P<assist>\d+)%\s+torque=(?P<torque>[-\d.]+)Nm\s+"
    r"servo=(?P<servo>\d+)%\s+fatigue=(?P<fatigue>\w+)\s+estop=(?P<estop>\w+)"
)

# MCU firmware log format (printed by printStatus() in the .ino via Monitor/Serial)
MCU_RE = re.compile(
    r"ADC mean=(?P<adc_mean>\d+)\s+min=\d+\s+max=\d+\s+pp=(?P<pp>\d+)\s*\|\s*"
    r"env=(?P<env>[\d.]+)\s+env_peak=(?P<env_peak>[\d.]+)\s*\|\s*"
    r"effort=(?P<effort>[-\d.]+)\s+\((?P<zone>\w+)\)\s+servo=(?P<servo>\d+)%\s+estop=(?P<estop>\w+)"
)

MAXLEN = 300  # ~last N status updates kept for plotting


def board_log_stream(app_path):
    """Yield raw log lines from the board via adb, following live."""
    cmd = [
        "adb", "shell",
        f"TMPDIR=/tmp arduino-app-cli app logs {app_path} --follow",
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    try:
        for line in proc.stdout:
            yield line.rstrip("\n")
    finally:
        proc.terminate()


def parse(line):
    """Parse a log line. Returns a dict with source='mcu' or 'py', or None."""
    m = MCU_RE.search(line)
    if m:
        return {
            "source": "mcu",
            "env": float(m.group("env")),
            "env_peak": float(m.group("env_peak")),
            "pp": int(m.group("pp")),
            "adc_mean": int(m.group("adc_mean")),
            "effort": float(m.group("effort")),
            "zone": m.group("zone"),
            "servo": int(m.group("servo")),
            "estop": m.group("estop") not in ("False", "NO"),
        }
    m = STATUS_RE.search(line)
    if m:
        return {
            "source": "py",
            "effort": float(m.group("effort")),
            "zone": m.group("zone"),
            "assist": int(m.group("assist")),
            "torque": float(m.group("torque")),
            "servo": int(m.group("servo")),
            "fatigue": m.group("fatigue"),
            "estop": m.group("estop") == "True",
        }
    return None


def run_terminal(app_path):
    """Fallback: scrolling terminal bars (no matplotlib needed)."""
    print("matplotlib not available - using terminal display. Ctrl+C to stop.\n")
    for line in board_log_stream(app_path):
        s = parse(line)
        if not s:
            continue
        estop = " !!ESTOP!!" if s["estop"] else ""
        if s["source"] == "mcu":
            env_bar = "█" * int(s["env"] / 500 * 40)
            eff_bar = "#" * int(s["effort"] * 40)
            print(
                f"EMG  env={s['env']:5.0f} |{env_bar:<40}| "
                f"effort {s['effort']:.2f} ({s['zone']:<8}){estop}"
            )
        else:
            ass_bar = "=" * int(s["assist"] * 0.4)
            srv_bar = "*" * int(s["servo"] * 0.4)
            print(
                f"CTRL assist={s['assist']:3d}% |{ass_bar:<40}| "
                f"servo={s['servo']:3d}% |{srv_bar:<40}| {s.get('fatigue','')}{estop}"
            )


def reader_thread(app_path, out_queue, stop_event):
    """Runs on a background thread - blocking I/O here is fine, it never
    touches the GUI. Pushes parsed status dicts into out_queue."""
    for line in board_log_stream(app_path):
        if stop_event.is_set():
            break
        s = parse(line)
        if s:
            out_queue.put(s)


def run_plot(app_path):
    import matplotlib.pyplot as plt
    import matplotlib.patches as mpatches
    from matplotlib.animation import FuncAnimation

    # MCU data (high-rate: EMG envelope)
    t_mcu = deque(maxlen=MAXLEN)
    env = deque(maxlen=MAXLEN)
    effort_mcu = deque(maxlen=MAXLEN)
    servo_mcu = deque(maxlen=MAXLEN)

    # Python side data (effort/assist from main.py)
    t_py = deque(maxlen=MAXLEN)
    effort_py = deque(maxlen=MAXLEN)
    assist_py = deque(maxlen=MAXLEN)
    servo_py = deque(maxlen=MAXLEN)

    # IMPORTANT: log reading on a background thread → queue.
    # Animation update() only does non-blocking reads — never blocks the GUI thread.
    q: "queue.Queue[dict]" = queue.Queue()
    stop_event = threading.Event()
    thread = threading.Thread(target=reader_thread, args=(app_path, q, stop_event), daemon=True)
    thread.start()

    t0 = time.monotonic()

    fig, (ax_emg, ax_effort, ax_servo) = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    fig.suptitle("UNO Q Effort-Assist — live EMG dashboard", fontweight="bold", fontsize=13)

    # Panel 1 — raw EMG envelope
    (l_env,) = ax_emg.plot([], [], color="#e74c3c", lw=1.5, label="EMG envelope")
    ax_emg.set_ylim(0, 520)
    ax_emg.set_ylabel("Envelope (ADC)")
    ax_emg.axhline(10,  color="gray", lw=0.8, ls="--", label=f"baseline (10)")
    ax_emg.axhline(450, color="orange", lw=0.8, ls="--", label=f"MVC (450)")
    ax_emg.legend(loc="upper left", fontsize=8)
    ax_emg.grid(alpha=0.25)
    zone_text = ax_emg.text(0.99, 0.92, "", transform=ax_emg.transAxes,
                             ha="right", va="top", fontsize=10, fontweight="bold")

    # Panel 2 — effort level
    (l_effort_mcu,) = ax_effort.plot([], [], color="#3498db", lw=1.5, label="Effort (MCU)")
    (l_effort_py,)  = ax_effort.plot([], [], color="#2ecc71", lw=1.5, ls="--", label="Effort (py)")
    ax_effort.set_ylim(0, 1.05)
    ax_effort.set_ylabel("Effort (0–1)")
    ax_effort.axhline(0.3, color="gray", lw=0.6, ls=":")
    ax_effort.axhline(0.6, color="gray", lw=0.6, ls=":")
    ax_effort.text(0.01, 0.32, "low", transform=ax_effort.transAxes, fontsize=7, color="gray")
    ax_effort.text(0.01, 0.62, "moderate", transform=ax_effort.transAxes, fontsize=7, color="gray")
    ax_effort.legend(loc="upper left", fontsize=8)
    ax_effort.grid(alpha=0.25)

    # Panel 3 — servo / assist output
    (l_servo_mcu,) = ax_servo.plot([], [], color="#e67e22", lw=1.5, label="Servo % (MCU)")
    (l_assist_py,)  = ax_servo.plot([], [], color="#9b59b6", lw=1.5, ls="--", label="Assist % (py)")
    ax_servo.set_ylim(0, 105)
    ax_servo.set_ylabel("Output %")
    ax_servo.set_xlabel("Time (s)")
    ax_servo.legend(loc="upper left", fontsize=8)
    ax_servo.grid(alpha=0.25)

    def update(_frame):
        now = time.monotonic() - t0
        got_any = False
        while True:
            try:
                s = q.get_nowait()
            except queue.Empty:
                break
            got_any = True
            ts = time.monotonic() - t0
            if s["source"] == "mcu":
                t_mcu.append(ts)
                env.append(s["env"])
                effort_mcu.append(s["effort"])
                servo_mcu.append(s["servo"])
                label = f"{s['zone'].upper()}"
                if s["estop"]:
                    label += "  ⚠ ESTOP"
                zone_text.set_text(label)
                zone_text.set_color("red" if s["estop"] else "#2c3e50")
            else:
                t_py.append(ts)
                effort_py.append(s["effort"])
                assist_py.append(s["assist"])
                servo_py.append(s["servo"])

        if got_any:
            if t_mcu:
                l_env.set_data(t_mcu, env)
                l_effort_mcu.set_data(t_mcu, effort_mcu)
                l_servo_mcu.set_data(t_mcu, servo_mcu)
            if t_py:
                l_effort_py.set_data(t_py, effort_py)
                l_assist_py.set_data(t_py, assist_py)

            all_t = list(t_mcu) + list(t_py)
            if all_t:
                xmax = max(all_t)
                xmin = max(0, xmax - 30)
                for ax in (ax_emg, ax_effort, ax_servo):
                    ax.set_xlim(xmin, xmax + 0.5)

        return l_env, l_effort_mcu, l_servo_mcu, l_effort_py, l_assist_py, zone_text

    _anim = FuncAnimation(fig, update, interval=80, blit=False, cache_frame_data=False)
    plt.tight_layout()
    try:
        plt.show()
    finally:
        stop_event.set()


def main():
    parser = argparse.ArgumentParser(description="Live visualizer for UNO Q effort-assist (reads board over adb)")
    parser.add_argument("--app", default="/home/arduino/ArduinoApps/effort_assist",
                        help="App path on the board")
    parser.add_argument("--no-plot", action="store_true", help="Force terminal display")
    args = parser.parse_args()

    if args.no_plot:
        run_terminal(args.app)
        return

    try:
        import matplotlib  # noqa: F401
    except ImportError:
        run_terminal(args.app)
        return

    try:
        run_plot(args.app)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
