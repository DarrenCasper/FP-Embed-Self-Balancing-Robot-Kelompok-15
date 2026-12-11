#!/usr/bin/env python3
"""Record the robot's full log (P2) and draw report-ready graphs. Only pyserial is needed.

  python3 tools/plotter.py 15                     # record 15 s (robot arms itself, or hold it and use --arm)
  python3 tools/plotter.py 20 --arm               # sends 'g' first (hold the robot upright)
  python3 tools/plotter.py 20 --arm --drive F:4,S:3,B:4,S:3    # also drives: F/B/L/R held for N seconds, S = stand

Output in tools/out/: data_<time>.csv, plot_<time>.svg, settings_<time>.json
Panels: 1 raw vs filtered angle vs setpoint | 2 gyro rate and yaw rate | 3 PID terms (P, I, D, speed term V)
        4 left / right PWM | 5 longest control period (dtMax, us; ~5000 = steady 200 Hz)
Also prints a summary: mean/std of the error, peak, oscillation period, saturation, dtMax, and the
raw-vs-filtered noise (std of the sample-to-sample change).
Close any other serial monitor first: only one program can use the port.
"""
import glob
import json
import math
import os
import re
import sys
import time

import serial

ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
if not ports:
    sys.exit("No ESP32 serial port found. Connect the robot over USB.")
port = ports[0]
args = sys.argv[1:]
secs = float(args[0]) if args and not args[0].startswith("-") else 15.0
arm = "--arm" in args
drive = []
if "--drive" in args:
    for part in args[args.index("--drive") + 1].split(","):
        c, d = part.split(":")
        drive.append((c.upper(), float(d)))

rows, times, cols = [], [], None
settings = None
kv = re.compile(r"([A-Za-z]+):(-?[\d.]+)")
plan = [(0.2, "g")] if arm else []
t = 1.0 if arm else 0.0
for c, d in drive:
    if c == "S":
        plan.append((t, c))
    else:
        plan.extend((t + i * 0.15, c) for i in range(math.ceil(d / 0.15)))
    t += d
if drive:
    plan.append((t, "S"))

s = serial.Serial()
s.port, s.baudrate, s.timeout = port, 115200, 0.02
s.dtr = s.rts = False
s.open()
first_ms = None
try:
    time.sleep(4.5)  # allow for startup and gyro calibration if opening the port resets the board
    s.reset_input_buffer()
    s.write(b"P2\n")
    t0 = time.monotonic()
    pi = 0
    pending_line = b""
    while time.monotonic() - t0 < secs:
        now = time.monotonic() - t0
        while pi < len(plan) and plan[pi][0] <= now:
            s.write((plan[pi][1] + "\n").encode())
            pi += 1
        pending_line += s.readline()
        if not pending_line.endswith(b"\n"):
            continue
        line = pending_line.decode(errors="replace")
        pending_line = b""
        if line.startswith("settings,"):
            settings = {k: float(v) for k, v in kv.findall(line)}
        if not line.startswith("angle:") or "pwmL" not in line:
            continue
        sample = {k: float(v) for k, v in kv.findall(line)}
        sample_ms = sample.pop("ms", None)
        if "armed" not in sample:
            continue
        if cols is None:
            cols = list(sample)
            first_ms = sample_ms
            first_host = time.monotonic()
        if list(sample) == cols:
            elapsed = ((int(sample_ms - first_ms) % 2**32) / 1000
                       if sample_ms is not None and first_ms is not None else time.monotonic() - first_host)
            if elapsed > secs + 1:
                print("The ESP32 clock restarted during capture. Saving the samples before restart.")
                break
            rows.append(list(sample.values()))
            times.append(elapsed)
except KeyboardInterrupt:
    pass
finally:
    try:
        s.write(b"S\nx\nP0\n")
    finally:
        s.close()

if len(rows) < 10:
    sys.exit("No data received. Close other serial monitors and check the cable.")
n = len(rows)
col = lambda k: [r[cols.index(k)] for r in rows]
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(out, exist_ok=True)
stamp = time.strftime("%Y%m%d_%H%M%S")
with open(f"{out}/data_{stamp}.csv", "w") as f:
    f.write("t_s," + ",".join(cols) + "\n")
    for t, row in zip(times, rows):
        f.write(f"{t:.3f}," + ",".join(str(v) for v in row) + "\n")
with open(f"{out}/settings_{stamp}.json", "w") as f:
    json.dump({"settings": settings, "serial_port": port, "requested_duration_s": secs,
               "sample_count": n, "arm_requested": arm, "drive_plan": drive,
               "sample_clock": "esp32" if first_ms is not None else "host"}, f, indent=2)
    f.write("\n")

# ---------- SVG ----------
W, L, R = 1000, 64, 20
COLORS = ["#1f77b4", "#e45756", "#2ca02c", "#9467bd", "#ff7f0e", "#555"]
def panel(y0, h, title, series, unit=""):
    vals = [v for k, *_ in series for v in col(k)]
    lo, hi = min(vals), max(vals)
    if hi - lo < 1e-6:
        lo, hi = lo - 1, hi + 1
    pad = (hi - lo) * 0.08
    lo, hi = lo - pad, hi + pad
    sx = lambda t: L + (W - L - R) * t / secs
    sy = lambda v: y0 + h - (v - lo) / (hi - lo) * h
    o = [f'<rect x="{L}" y="{y0}" width="{W-L-R}" height="{h}" fill="#fff" stroke="#999"/>',
         f'<text x="{L}" y="{y0-7}" font-size="14" font-family="sans-serif" font-weight="bold">{title}</text>']
    for k in range(5):
        v = lo + (hi - lo) * k / 4
        yy = sy(v)
        o.append(f'<line x1="{L}" x2="{W-R}" y1="{yy:.1f}" y2="{yy:.1f}" stroke="#eee"/>')
        o.append(f'<text x="{L-6}" y="{yy+4:.1f}" font-size="11" text-anchor="end" font-family="sans-serif">{v:.1f}{unit}</text>')
    if lo < 0 < hi:
        o.append(f'<line x1="{L}" x2="{W-R}" y1="{sy(0):.1f}" y2="{sy(0):.1f}" stroke="#bbb" stroke-dasharray="3,3"/>')
    for k in range(int(secs) // 2 + 1):
        xx = sx(k * 2)
        o.append(f'<text x="{xx:.1f}" y="{y0+h+14}" font-size="11" text-anchor="middle" font-family="sans-serif">{k*2} s</text>')
    lx = L + 8
    for j, (k, name, *dash) in enumerate(series):
        c = COLORS[j % len(COLORS)]
        pts = " ".join(f"{sx(t):.1f},{sy(v):.1f}" for t, v in zip(times, col(k)))
        da = ' stroke-dasharray="5,4"' if dash and dash[0] else ""
        o.append(f'<polyline points="{pts}" fill="none" stroke="{c}" stroke-width="1.4"{da}/>')
        o.append(f'<text x="{lx}" y="{y0+15}" font-size="12" fill="{c}" font-family="sans-serif">— {name}</text>')
        lx += 200
    return "\n".join(o)

panels = [
    (230, "Sudut pitch: raw (akselerometer) vs filtered (komplementer) vs setpoint",
     [("raw", "raw"), ("angle", "filtered"), ("set", "setpoint", True)], "°"),
    (130, "Laju sudut (giroskop) dan laju yaw", [("rate", "pitch rate"), ("yaw", "yaw rate")], "°/s"),
    (150, "Suku kontrol PID", [("P", "P"), ("I", "I"), ("D", "D"), ("V", "V (kecepatan)")], ""),
    (140, "PWM roda kiri / kanan", [("pwmL", "PWM kiri"), ("pwmR", "PWM kanan")], ""),
    (90, "Periode kontrol terpanjang (µs, ideal 5000)", [("dtMax", "dtMax")], " µs"),
]
y = 40
parts = []
for h, title, series, unit in panels:
    parts.append(panel(y, h, title, series, unit))
    y += h + 48
svg = f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{y}" style="background:#fff">\n' + "\n".join(parts) + "\n</svg>"
open(f"{out}/plot_{stamp}.svg", "w").write(svg)

# ---------- summary ----------
err = [a - b for a, b in zip(col("angle"), col("set"))]
mean = sum(err) / n
std = math.sqrt(sum((v - mean) ** 2 for v in err) / n)
cross = [i for i in range(1, n) if (err[i - 1] - mean) * (err[i] - mean) < 0]
period = 2 * (times[cross[-1]] - times[cross[0]]) / (len(cross) - 1) if len(cross) > 2 else float("nan")
def noise(k):
    values = col(k)
    return math.sqrt(sum((after - before) ** 2 for before, after in zip(values, values[1:])) / (n - 1))

pwm_limit = settings["maxPwm"] if settings and "maxPwm" in settings else 255
armed_pwm = [(a + b) / 2 for a, b, on in zip(col("pwmL"), col("pwmR"), col("armed")) if on]
sat = 100 * sum(abs(pwm) >= pwm_limit for pwm in armed_pwm) / len(armed_pwm) if armed_pwm else 0.0
print(f"{n} samples over {times[-1]:.2f} s | {sum(col('armed'))/n*100:.0f}% of samples armed")
print(f"filtered error from setpoint: mean {mean:+.2f} deg, std {std:.2f} deg, peak {max(abs(v) for v in err):.1f} deg")
print(f"oscillation period about {period:.2f} s" if period == period else "no clear oscillation")
print(f"sample-to-sample noise: raw {noise('raw'):.2f} deg, filtered {noise('angle'):.2f} deg")
print(f"Pitch PWM at/above {pwm_limit:.0f}: {sat:.0f}% of armed samples | worst loop interval: {max(col('dtMax')):.0f} us")
if settings is None:
    print("The firmware did not report a settings snapshot.")
print(f"saved in {out}: data_{stamp}.csv, plot_{stamp}.svg, settings_{stamp}.json")
