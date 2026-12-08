
import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from scipy.signal import butter, sosfiltfilt, welch

parser = argparse.ArgumentParser()
parser.add_argument("csv_file")
parser.add_argument("--cutoff", type=float, default=5.0)
args = parser.parse_args()

df = pd.read_csv(args.csv_file)
df = df.sort_values("time")
df = df.drop_duplicates("time")

if len(df) < 30:
    raise ValueError("Insufficient recorded samples")

t = df["time"].to_numpy()
t = t - t[0]

dt = np.diff(t)
fs = 1.0 / np.median(dt)

forces = ["Fx", "Fy", "Fz"]
torques = ["Tx", "Ty", "Tz"]
channels = forces + torques

out = Path("plots") / Path(args.csv_file).stem
out.mkdir(parents=True, exist_ok=True)

print(f"Estimated sampling rate: {fs:.2f} Hz")

def save_plot(name):
    plt.tight_layout()
    plt.savefig(out / f"{name}.png", dpi=200)
    plt.close()

def time_plot(columns, title, unit, name):
    plt.figure(figsize=(12, 4))
    for col in columns:
        plt.plot(t, df[col], label=col, linewidth=1)
    plt.xlabel("Time [s]")
    plt.ylabel(unit)
    plt.title(title)
    plt.legend()
    plt.grid(alpha=0.3)
    save_plot(name)

# 1. Individual force/torque signals

for col in channels:
    unit = "N" if col in forces else "Nm"
    time_plot([col], col, unit, col)

# 2. Combined measurements

time_plot(forces, "Force measurements", "Force [N]",
          "forces")

time_plot(torques, "Torque measurements", "Torque [Nm]",
          "torques")

time_plot(["F_mag"], "Resultant force", "Force [N]",
          "force_magnitude")

time_plot(["T_mag"], "Resultant torque", "Torque [Nm]",
          "torque_magnitude")

# 3. Histograms

for col in channels:
    plt.figure(figsize=(7, 4))
    plt.hist(df[col], bins=50, alpha=0.8)
    plt.title(f"{col} distribution")
    plt.xlabel("N" if col in forces else "Nm")
    plt.ylabel("Sample count")
    plt.grid(alpha=0.3)
    save_plot(f"histogram_{col}")

# 4. Box plots

for cols, name, unit in [
    (forces, "force", "N"),
    (torques, "torque", "Nm")
]:
    plt.figure(figsize=(7, 5))
    plt.boxplot([df[c] for c in cols], tick_labels=cols)
    plt.ylabel(unit)
    plt.title(f"{name.capitalize()} distribution")
    plt.grid(alpha=0.3)
    save_plot(f"boxplot_{name}")

# 5. Uniform time grid for filtering and FFT

tu = np.arange(0, t[-1], 1 / fs)

if not 0 < args.cutoff < fs / 2:
    raise ValueError("Invalid filter cutoff frequency")

sos = butter(
    4, args.cutoff,
    fs=fs,
    btype="lowpass",
    output="sos"
)

for col in channels:
    raw = np.interp(tu, t, df[col])
    filtered = sosfiltfilt(sos, raw)

    # Raw vs filtered
    plt.figure(figsize=(12, 4))
    plt.plot(t, df[col], alpha=0.5, label="Measured")
    plt.plot(tu, filtered, label="Filtered")
    plt.xlabel("Time [s]")
    plt.ylabel("N" if col in forces else "Nm")
    plt.title(f"{col}: raw vs filtered")
    plt.legend()
    plt.grid(alpha=0.3)
    save_plot(f"filtered_{col}")

    # Frequency spectrum using Welch PSD
    freq, psd = welch(
        raw,
        fs=fs,
        nperseg=min(1024, len(raw))
    )

    plt.figure(figsize=(8, 4))
    plt.semilogy(freq, np.maximum(psd, 1e-20))
    plt.xlabel("Frequency [Hz]")
    plt.ylabel("PSD [N²/Hz]" if col in forces
               else "PSD [(Nm)²/Hz]")
    plt.title(f"{col}: power spectral density")
    plt.grid(alpha=0.3)
    save_plot(f"spectrum_{col}")

    # Drift / rolling mean
    window = max(1, int(fs * 5))
    rolling = df[col].rolling(
        window, min_periods=1
    ).mean()

    plt.figure(figsize=(12, 4))
    plt.plot(t, df[col], alpha=0.3)
    plt.plot(t, rolling, label="5 s rolling mean")
    plt.xlabel("Time [s]")
    plt.ylabel("N" if col in forces else "Nm")
    plt.title(f"{col}: drift")
    plt.legend()
    plt.grid(alpha=0.3)
    save_plot(f"drift_{col}")

# 6. Robot position and velocity

time_plot(["X", "Y", "Z"],
          "TCP position", "Position [m]",
          "tcp_position")

time_plot(["Vx", "Vy", "Vz"],
          "TCP linear velocity", "Velocity [m/s]",
          "tcp_velocity")

time_plot(["Wx", "Wy", "Wz"],
          "TCP angular velocity", "Velocity [rad/s]",
          "tcp_angular_velocity")

# 7. Sampling interval

plt.figure(figsize=(12, 4))
plt.plot(t[1:], dt * 1000)
plt.xlabel("Time [s]")
plt.ylabel("Sampling interval [ms]")
plt.title("RTDE sampling intervals")
plt.grid(alpha=0.3)
save_plot("sampling_interval")

# 8. Statistical summary

summary = []

for col in channels:
    values = df[col].to_numpy()
    n = max(1, int(len(values) * 0.1))

    summary.append({
        "channel": col,
        "mean": np.mean(values),
        "std_dev": np.std(values, ddof=1),
        "rms": np.sqrt(np.mean(values ** 2)),
        "min": np.min(values),
        "max": np.max(values),
        "peak_to_peak": np.ptp(values),
        "drift": np.mean(values[-n:]) -
                 np.mean(values[:n])
    })

summary_df = pd.DataFrame(summary)
summary_df.to_csv(out / "statistics.csv", index=False)

print(summary_df.to_string(index=False))

print(f"\nSamples: {len(df)}")
print(f"Duration: {t[-1]:.2f} s")
print(f"Median interval: {np.median(dt)*1000:.3f} ms")
print(f"Maximum interval: {np.max(dt)*1000:.3f} ms")
print(f"All plots saved to: {out}")
