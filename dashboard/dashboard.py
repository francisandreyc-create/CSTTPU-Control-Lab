import serial
import csv
import math
import time
import numpy as np
import matplotlib.pyplot as plt

from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button, TextBox
from collections import deque
from datetime import datetime
from pathlib import Path


# ==========================================
# CSTTPU V1.2 - LIVE CONTROL & AUTO-ANALYSIS DASHBOARD
# ==========================================

PORT = "COM5"
BAUD_RATE = 115200

DISPLAY_WINDOW = 120
MAX_POINTS = 3000
STALE_TIMEOUT = 3.0

# Empirical span from Experiment 01 (update if using a float)
RAW_EMPTY_MM = 190.0
RAW_FULL_MM = 80.0
TANK_HEIGHT_CM = 17.78

# Initial Setpoints (must match src/main.cpp defaults)
current_ts = 50.0
current_ls = 11.0

# ---------- STORAGE ----------

timestamps = deque(maxlen=MAX_POINTS)
temperatures = deque(maxlen=MAX_POINTS)
levels = deque(maxlen=MAX_POINTS)

# Full session arrays for post-run performance analysis
rec_times = []
rec_temps = []
rec_levels = []
rec_ts = []
rec_ls = []

buffer = ""
last_received = None
last_timestamp = None
restart_detected = False

recording = False
csv_file = None
writer = None
filepath = None
record_count = 0

data_dir = Path(__file__).parent / "data"
data_dir.mkdir(exist_ok=True)

# ---------- SERIAL CONNECTION ----------

ser = serial.Serial(PORT, BAUD_RATE, timeout=0)
print(f"Connected to {PORT}")

# ---------- DASHBOARD LAYOUT ----------

fig, (ax_temp, ax_dist) = plt.subplots(2, 1, figsize=(10.5, 8.0), sharex=True)

fig.suptitle(
    "CSTTPU Process Monitoring, Control & Performance System",
    fontsize=14,
    fontweight="bold"
)

fig.subplots_adjust(top=0.82, bottom=0.26, hspace=0.45)

status_text = fig.text(0.5, 0.915, "Waiting for sensor data...", ha="center", fontsize=11)

cmd_status_text = fig.text(
    0.5, 0.88,
    "Mode: MANUAL | Commands: AUTO, MAN, STOP, TS=35, LS=11.0, PUMP=50, VALVE=50",
    ha="center",
    fontsize=9.5,
    color="navy"
)

analysis_text = fig.text(
    0.5, 0.845,
    "Analysis: Click 'Start Recording' -> Run test -> Click 'Stop Recording' for instant metrics",
    ha="center",
    fontsize=9.2,
    color="dimgray",
    fontweight="bold"
)

record_text = fig.text(0.5, 0.02, "Recording stopped", ha="center", fontsize=10)

temp_line, = ax_temp.plot([], [], color="darkorange", linewidth=1.8, label="Measured Temp")
temp_sp_line = ax_temp.axhline(current_ts, color="red", linestyle="--", linewidth=1.2, label="Setpoint")

lvl_line, = ax_dist.plot([], [], color="royalblue", linewidth=1.8, label="Estimated Level")
lvl_sp_line = ax_dist.axhline(current_ls, color="green", linestyle="--", linewidth=1.2, label="Setpoint")

ax_temp.set_ylabel("Temperature (°C)")
ax_dist.set_ylabel("Liquid Level (cm)")
ax_dist.set_xlabel("Arduino elapsed time (s)")

ax_temp.set_title("Process Temperature")
ax_dist.set_title("Liquid Level")

for ax in (ax_temp, ax_dist):
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left", fontsize=8.5)


# ---------- PERFORMANCE ANALYSIS ENGINE ----------

def compute_loop_metrics(t_arr, y_arr, sp_arr, tol_band):
    valid = np.isfinite(t_arr) & np.isfinite(y_arr) & np.isfinite(sp_arr)
    t = t_arr[valid]
    y = y_arr[valid]
    sp = sp_arr[valid]

    if len(t) < 5:
        return None

    # Focus on the last setpoint segment in the recording
    sp_target = sp[-1]
    change_idx = np.where(np.abs(sp - sp_target) > 1e-4)[0]
    start_idx = (change_idx[-1] + 1) if len(change_idx) > 0 else 0

    t_seg = t[start_idx:] - t[start_idx]
    y_seg = y[start_idx:]

    if len(t_seg) < 4:
        return None

    y0 = y_seg[0]
    step = sp_target - y0
    err = sp_target - y_seg

    # Integral of Absolute Error (IAE)
    dt = np.diff(t_seg, prepend=t_seg[0])
    iae = float(np.sum(np.abs(err) * dt))

    # Steady-state error (average of last 15% of samples)
    tail_n = max(2, int(0.15 * len(y_seg)))
    ss_val = float(np.mean(y_seg[-tail_n:]))
    ess = abs(sp_target - ss_val)

    # Rise time (10% to 90%) & Overshoot (only meaningful if step is significant)
    rise_time = math.nan
    overshoot = 0.0
    if abs(step) > tol_band:
        y10 = y0 + 0.10 * step
        y90 = y0 + 0.90 * step
        if step > 0:
            idx10 = np.where(y_seg >= y10)[0]
            idx90 = np.where(y_seg >= y90)[0]
            peak = float(np.max(y_seg))
            if peak > sp_target:
                overshoot = ((peak - sp_target) / abs(step)) * 100.0
        else:
            idx10 = np.where(y_seg <= y10)[0]
            idx90 = np.where(y_seg <= y90)[0]
            trough = float(np.min(y_seg))
            if trough < sp_target:
                overshoot = ((sp_target - trough) / abs(step)) * 100.0

        if len(idx10) > 0 and len(idx90) > 0 and idx90[0] >= idx10[0]:
            rise_time = float(t_seg[idx90[0]] - t_seg[idx10[0]])

    # Settling time (last time error exceeds tolerance band)
    outside = np.where(np.abs(err) > tol_band)[0]
    if len(outside) == 0:
        settling_time = 0.0
    elif outside[-1] < len(t_seg) - 1:
        settling_time = float(t_seg[outside[-1] + 1])
    else:
        settling_time = math.nan

    return {
        "target": sp_target,
        "final": ss_val,
        "ess": ess,
        "rise_time": rise_time,
        "settling_time": settling_time,
        "overshoot": overshoot,
        "iae": iae
    }


def run_post_experiment_analysis():
    if len(rec_times) < 5:
        analysis_text.set_text("Analysis: Not enough samples recorded (record at least 5 seconds).")
        analysis_text.set_color("darkred")
        return

    t_arr = np.array(rec_times, dtype=float)
    temp_arr = np.array(rec_temps, dtype=float)
    lvl_arr = np.array(rec_levels, dtype=float)
    ts_arr = np.array(rec_ts, dtype=float)
    ls_arr = np.array(rec_ls, dtype=float)

    m_temp = compute_loop_metrics(t_arr, temp_arr, ts_arr, tol_band=0.5)   # +/- 0.5 C band
    m_lvl = compute_loop_metrics(t_arr, lvl_arr, ls_arr, tol_band=0.3)     # +/- 0.3 cm band

    def fmt(val, suffix="s"):
        return f"{val:.1f}{suffix}" if math.isfinite(val) else "Not settled"

    summary_lines = ["=== CSTTPU EXPERIMENTAL PERFORMANCE REPORT ==="]

    if m_lvl:
        lvl_str = (
            f"LEVEL (SP={m_lvl['target']:.1f}cm): Final={m_lvl['final']:.2f}cm | "
            f"ess={m_lvl['ess']:.2f}cm | tr={fmt(m_lvl['rise_time'])} | "
            f"ts={fmt(m_lvl['settling_time'])} | %OS={m_lvl['overshoot']:.1f}% | IAE={m_lvl['iae']:.1f}"
        )
        summary_lines.append(lvl_str)
    else:
        lvl_str = "LEVEL: Insufficient valid data"

    if m_temp:
        temp_str = (
            f"TEMP  (SP={m_temp['target']:.1f}C): Final={m_temp['final']:.2f}C | "
            f"ess={m_temp['ess']:.2f}C | tr={fmt(m_temp['rise_time'])} | "
            f"ts={fmt(m_temp['settling_time'])} | %OS={m_temp['overshoot']:.1f}% | IAE={m_temp['iae']:.1f}"
        )
        summary_lines.append(temp_str)
    else:
        temp_str = "TEMP: Insufficient valid data"

    report_block = "\n".join(summary_lines)
    print("\n" + report_block + "\n")

    # Update banner on dashboard so panel can see immediately
    analysis_text.set_text(f"{lvl_str}\n{temp_str}")
    analysis_text.set_color("darkgreen")

    # Save text report alongside the CSV
    if filepath is not None:
        report_path = filepath.with_suffix(".txt")
        report_path.write_text(report_block + "\n", encoding="utf-8")
        print(f"Performance report saved: {report_path}")


# ---------- SERIAL COMMAND SENDER ----------

def send_serial_command(cmd_str):
    global current_ts, current_ls
    clean_cmd = cmd_str.strip().upper()
    if not clean_cmd:
        return

    # Update dashboard setpoint lines if user changes TS or LS
    try:
        if clean_cmd.startswith("TS="):
            val = float(clean_cmd.split("=")[1])
            current_ts = max(25.0, min(60.0, val))
            temp_sp_line.set_ydata([current_ts, current_ts])
        elif clean_cmd.startswith("LS="):
            val = float(clean_cmd.split("=")[1])
            current_ls = max(3.0, min(14.5, val))
            lvl_sp_line.set_ydata([current_ls, current_ls])
    except ValueError:
        pass

    try:
        ser.write((clean_cmd + "\n").encode("utf-8"))
        cmd_status_text.set_text(f"Last Command Sent: {clean_cmd}  (TS={current_ts:.1f}°C, LS={current_ls:.1f}cm)")
        cmd_status_text.set_color("darkgreen" if clean_cmd == "AUTO" else "navy")
        if clean_cmd == "STOP":
            cmd_status_text.set_color("darkred")
        print(f"Sent command: {clean_cmd}")
    except serial.SerialException as e:
        cmd_status_text.set_text(f"Command Failed: {e}")
        cmd_status_text.set_color("red")


def on_text_submit(text):
    send_serial_command(text)
    cmd_box.set_val("")


# ---------- RECORDING FUNCTIONS ----------

def start_recording(event):
    global recording, csv_file, writer, filepath, record_count
    global rec_times, rec_temps, rec_levels, rec_ts, rec_ls

    if recording or restart_detected:
        return

    rec_times, rec_temps, rec_levels, rec_ts, rec_ls = [], [], [], [], []

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    filepath = data_dir / f"CSTTPU_Experimental_{stamp}.csv"

    csv_file = open(filepath, "w", newline="", encoding="utf-8")
    writer = csv.writer(csv_file)

    writer.writerow([
        "Time_s",
        "Temperature_C",
        "Raw_Distance_mm",
        "Bench_Corrected_mm",
        "Temperature_Valid",
        "Distance_Valid",
        "Estimated_Level_cm",
        "Temp_Setpoint_C",
        "Level_Setpoint_cm"
    ])
    csv_file.flush()

    record_count = 0
    recording = True
    analysis_text.set_text("Recording in progress... Metrics will auto-calculate when you click 'Stop Recording'")
    analysis_text.set_color("darkorange")
    print(f"Recording started: {filepath}")


def stop_recording(event=None):
    global recording, csv_file, writer

    was_recording = recording
    recording = False

    if csv_file is not None:
        csv_file.close()
        csv_file = None
        writer = None

    record_text.set_text(f"Recording stopped | {record_count} rows saved")
    record_text.set_color("black")

    if filepath is not None:
        print(f"Data saved: {filepath}")

    if was_recording:
        run_post_experiment_analysis()


def export_graph(event):
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    graph_path = data_dir / f"CSTTPU_Graph_{stamp}.png"
    fig.savefig(graph_path, dpi=200, bbox_inches="tight")
    print(f"Graph saved: {graph_path}")


# ---------- WIDGETS ----------

cmd_ax = fig.add_axes([0.16, 0.135, 0.32, 0.045])
auto_ax = fig.add_axes([0.50, 0.135, 0.13, 0.045])
man_ax = fig.add_axes([0.64, 0.135, 0.11, 0.045])
stop_ax = fig.add_axes([0.76, 0.135, 0.13, 0.045])

cmd_box = TextBox(cmd_ax, "Cmd: ", initial="")
auto_button = Button(auto_ax, "AUTO (PI)", color="lightgreen", hovercolor="limegreen")
man_button = Button(man_ax, "MANUAL", color="lightyellow", hovercolor="khaki")
stop_button = Button(stop_ax, "STOP", color="salmon", hovercolor="tomato")

cmd_box.on_submit(on_text_submit)
auto_button.on_clicked(lambda event: send_serial_command("AUTO"))
man_button.on_clicked(lambda event: send_serial_command("MAN"))
stop_button.on_clicked(lambda event: send_serial_command("STOP"))

start_ax = fig.add_axes([0.12, 0.065, 0.23, 0.048])
stop_rec_ax = fig.add_axes([0.39, 0.065, 0.23, 0.048])
export_ax = fig.add_axes([0.66, 0.065, 0.23, 0.048])

start_button = Button(start_ax, "Start Recording")
stop_button_rec = Button(stop_rec_ax, "Stop & Analyze")
export_button = Button(export_ax, "Export Graph")

start_button.on_clicked(start_recording)
stop_button_rec.on_clicked(stop_recording)
export_button.on_clicked(export_graph)


# ---------- DATA LOOP ----------

def update(frame):
    global buffer, last_received, record_count, last_timestamp, restart_detected

    if restart_detected:
        return temp_line, lvl_line

    try:
        waiting = ser.in_waiting
        if waiting:
            buffer += ser.read(waiting).decode("utf-8", errors="replace")
    except serial.SerialException:
        stop_recording()
        status_text.set_text("Serial connection lost")
        status_text.set_color("red")
        return temp_line, lvl_line

    while "\n" in buffer:
        line, buffer = buffer.split("\n", 1)
        line = line.strip()

        if not line or line.startswith("#") or line.startswith("Time_s"):
            continue

        fields = line.split(",")
        if len(fields) != 6:
            continue

        try:
            t = float(fields[0])
            temp_valid = fields[4] == "1"
            dist_valid = fields[5] == "1"
            temp = float(fields[1]) if temp_valid else math.nan
            raw = float(fields[2]) if dist_valid else math.nan
        except ValueError:
            continue

        if not math.isfinite(t):
            continue

        if last_timestamp is not None and t < last_timestamp:
            stop_recording()
            restart_detected = True
            status_text.set_text("Arduino restarted. Restart dashboard.")
            status_text.set_color("red")
            return temp_line, lvl_line

        last_timestamp = t
        last_received = time.monotonic()

        if math.isfinite(raw):
            est_lvl = ((RAW_EMPTY_MM - raw) / (RAW_EMPTY_MM - RAW_FULL_MM)) * TANK_HEIGHT_CM
            est_lvl = max(0.0, min(TANK_HEIGHT_CM + 2.0, est_lvl))
        else:
            est_lvl = math.nan

        timestamps.append(t)
        temperatures.append(temp)
        levels.append(est_lvl)

        if recording:
            rec_times.append(t)
            rec_temps.append(temp)
            rec_levels.append(est_lvl)
            rec_ts.append(current_ts)
            rec_ls.append(current_ls)

            writer.writerow(fields + [
                f"{est_lvl:.3f}" if math.isfinite(est_lvl) else "NA",
                f"{current_ts:.2f}",
                f"{current_ls:.2f}"
            ])
            csv_file.flush()
            record_count += 1

    # ---------- STATUS & PLOTS ----------

    if last_received is None:
        status_text.set_text("Waiting for sensor data...")
        status_text.set_color("gray")
    elif time.monotonic() - last_received > STALE_TIMEOUT:
        status_text.set_text("WARNING: Sensor data is stale")
        status_text.set_color("red")
    else:
        temp_ok = math.isfinite(temperatures[-1])
        lvl_ok = math.isfinite(levels[-1])
        status_text.set_text(
            f"Temperature: {'VALID' if temp_ok else 'INVALID'}  |  "
            f"Level Sensor: {'VALID' if lvl_ok else 'INVALID'}"
        )
        status_text.set_color("green" if temp_ok and lvl_ok else "red")

    if timestamps:
        temp_line.set_data(timestamps, temperatures)
        lvl_line.set_data(timestamps, levels)

        ax_temp.set_xlim(max(0, timestamps[-1] - DISPLAY_WINDOW), max(10, timestamps[-1]))

        for ax in (ax_temp, ax_dist):
            ax.relim()
            ax.autoscale_view(scalex=False)

        curr_t = temperatures[-1]
        curr_l = levels[-1]

        if math.isfinite(curr_t):
            ax_temp.set_title(
                f"Process Temperature: {curr_t:.2f} °C  (SP: {current_ts:.1f} °C | Err: {current_ts - curr_t:+.2f} °C)"
            )
        else:
            ax_temp.set_title("Process Temperature: INVALID")

        if math.isfinite(curr_l):
            ax_dist.set_title(
                f"Liquid Level: {curr_l:.2f} cm  (SP: {current_ls:.1f} cm | Err: {current_ls - curr_l:+.2f} cm)"
            )
        else:
            ax_dist.set_title("Liquid Level: INVALID")

    if recording:
        record_text.set_text(f"RECORDING | {record_count} rows saved")
        record_text.set_color("red")

    return temp_line, lvl_line


animation = FuncAnimation(fig, update, interval=250, cache_frame_data=False)

try:
    plt.show()
finally:
    stop_recording()
    ser.close()
    print("Dashboard closed.")
