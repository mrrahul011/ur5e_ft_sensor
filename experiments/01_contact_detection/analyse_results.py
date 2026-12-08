import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parent


def save_plot(folder, name, x, curves,
              xlabel, ylabel,
              threshold=None,
              trigger=None):

    fig, ax = plt.subplots(figsize=(11, 5))

    for label, values in curves.items():
        ax.plot(x, values, label=label, linewidth=1.2)

    if threshold is not None:

        ax.axhline(
            threshold,
            linestyle="--",
            color="red",
            label="Threshold"
        )

    if trigger is not None:

        ax.axvline(
            trigger,
            linestyle="--",
            color="black",
            label="Detection"
        )

    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_title(name.replace("_", " ").title())

    ax.grid(True, alpha=0.3)
    ax.legend()

    fig.tight_layout()

    fig.savefig(
        folder / f"{name}.png",
        dpi=180
    )

    plt.close(fig)


def baseline_analysis(folder):

    df = pd.read_csv(folder / "baseline.csv")

    if df.empty:
        return

    cols = [
        "fx_n", "fy_n", "fz_n",
        "tx_nm", "ty_nm", "tz_nm"
    ]

    stats = pd.DataFrame({
        "mean": df[cols].mean(),
        "std": df[cols].std(),
        "minimum": df[cols].min(),
        "maximum": df[cols].max(),
        "peak_to_peak":
            df[cols].max() - df[cols].min()
    })

    stats.to_csv(folder / "baseline_statistics.csv")

    save_plot(
        folder,
        "baseline_forces",
        df["time_s"],
        {
            "Fx": df["fx_n"],
            "Fy": df["fy_n"],
            "Fz": df["fz_n"]
        },
        "Time [s]",
        "Force [N]"
    )

    save_plot(
        folder,
        "baseline_torques",
        df["time_s"],
        {
            "Tx": df["tx_nm"],
            "Ty": df["ty_nm"],
            "Tz": df["tz_nm"]
        },
        "Time [s]",
        "Torque [Nm]"
    )

    print("\nBASELINE STATISTICS")
    print(stats.round(4))


def contact_analysis(folder):

    path = folder / "telemetry.csv"

    if not path.exists():
        return None

    df = pd.read_csv(path)

    if df.empty:
        return None

    cfg = json.loads(
        (folder / "config.json").read_text()
    )

    threshold = cfg["contact_threshold_n"]

    active = df[df["status"] == 20]

    completed = df[df["status"] == 30]

    detected = df[df["status"] == 21]

    trigger_time = None

    if not detected.empty:

        trigger_time = float(
            detected["time_s"].iloc[0]
        )

    elif not completed.empty:

        # RTDE can miss short-lived controller states.
        # This is completion time, not detection time.
        print("Exact detection timestamp unavailable")

    t = df["time_s"]

    save_plot(
        folder,
        "01_forces",
        t,
        {
            "Fx": df["fx_n"],
            "Fy": df["fy_n"],
            "Fz": df["fz_n"]
        },
        "Time [s]",
        "Force [N]",
        trigger=trigger_time
    )

    save_plot(
        folder,
        "02_torques",
        t,
        {
            "Tx": df["tx_nm"],
            "Ty": df["ty_nm"],
            "Tz": df["tz_nm"]
        },
        "Time [s]",
        "Torque [Nm]",
        trigger=trigger_time
    )

    save_plot(
        folder,
        "03_displacement",
        t,
        {"Displacement": df["displacement_mm"]},
        "Time [s]",
        "Displacement [mm]",
        trigger=trigger_time
    )

    save_plot(
        folder,
        "04_velocity",
        t,
        {"Velocity": df["velocity_mm_s"]},
        "Time [s]",
        "Velocity [mm/s]",
        trigger=trigger_time
    )

    save_plot(
        folder,
        "05_contact_force",
        t,
        {"Contact force": df["contact_force_n"]},
        "Time [s]",
        "Force [N]",
        threshold=threshold,
        trigger=trigger_time
    )

    save_plot(
        folder,
        "06_force_displacement",
        df["displacement_mm"],
        {"Contact force": df["contact_force_n"]},
        "Displacement [mm]",
        "Force [N]",
        threshold=threshold
    )

    save_plot(
        folder,
        "07_wrench_magnitude",
        t,
        {"Force magnitude": df["force_norm_n"]},
        "Time [s]",
        "Force [N]",
        trigger=trigger_time
    )

    dt = np.diff(df["robot_time"])

    dt = dt[dt > 0]

    metrics = {
        "trial": folder.name,
        "final_status": int(df["status"].iloc[-1]),
        "contact_detected": not completed.empty,

        "threshold_n": threshold,

        "commanded_velocity_mm_s":
            cfg["approach_velocity_m_s"] * 1000,

        "rtde_mean_hz":
            float(1 / np.mean(dt)) if len(dt) else None,

        "max_sample_gap_ms":
            float(np.max(dt) * 1000) if len(dt) else None,

        "max_force_norm_n":
            float(df["force_norm_n"].max()),

        "max_torque_norm_nm":
            float(df["torque_norm_nm"].max())
    }

    if not completed.empty:

        result = completed.iloc[0]

        detection_mm = (
            result["trigger_displacement_m"] * 1000
        )

        stop_mm = (
            result["stop_displacement_m"] * 1000
        )

        peak_force = float(
            df["contact_force_n"].max()
        )

        metrics.update({
            "detection_displacement_mm": detection_mm,

            "stop_displacement_mm": stop_mm,

            "stopping_distance_mm":
                stop_mm - detection_mm,

            "force_at_detection_n":
                result["trigger_force_n"],

            "peak_contact_force_n": peak_force,

            "force_overshoot_n":
                max(0.0, peak_force - threshold),

            "force_overshoot_percent":
                max(0.0, peak_force - threshold)
                / threshold * 100
        })

        # Absolute stopping position is more useful
        # than travel distance for repeatability.
        metrics["stop_x_mm"] = result["x_m"] * 1000
        metrics["stop_y_mm"] = result["y_m"] * 1000
        metrics["stop_z_mm"] = result["z_m"] * 1000

        direction = np.asarray(
            cfg["approach_direction"],
            dtype=float
        )

        direction /= np.linalg.norm(direction)

        metrics["stop_axis_position_mm"] = float(
            np.dot(
                result[["x_m", "y_m", "z_m"]]
                .to_numpy(dtype=float),
                direction
            ) * 1000
        )

        if trigger_time is not None:

            metrics["observed_stop_time_ms"] = (
                result["time_s"] - trigger_time
            ) * 1000

    pd.DataFrame([metrics]).to_csv(
        folder / "metrics.csv",
        index=False
    )

    print("\nEXPERIMENT METRICS")

    for key, value in metrics.items():
        print(f"{key}: {value}")

    return metrics


def repeatability_analysis():

    records = []

    for folder in (ROOT / "results").glob("contact_*"):

        if (folder / "telemetry.csv").exists():

            metrics = contact_analysis(folder)

            if metrics:
                records.append(metrics)

    if not records:

        print("No contact trials available")
        return

    df = pd.DataFrame(records)

    df.to_csv(
        ROOT / "results/all_trials.csv",
        index=False
    )

    valid = df[df["contact_detected"] == True]

    print("\nContact detection success rate:")
    print(f"{len(valid)}/{len(df)}")

    if valid.empty:
        return

    columns = [
        "detection_displacement_mm",
        "stop_axis_position_mm",
        "stopping_distance_mm",
        "peak_contact_force_n",
        "force_overshoot_n"
    ]

    # Compare only matching speed/threshold settings.
    for key, group in valid.groupby([
        "commanded_velocity_mm_s",
        "threshold_n"
    ]):

        print("\nVelocity / threshold:", key)
        print(group[columns].describe())

    for column in columns:

        save_plot(
            ROOT / "results",
            f"repeatability_{column}",
            np.arange(1, len(valid) + 1),
            {column: valid[column]},
            "Successful trial",
            column
        )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--folder",
        type=Path
    )

    parser.add_argument(
        "--all",
        action="store_true"
    )

    args = parser.parse_args()

    if args.all:

        repeatability_analysis()

    elif args.folder:

        baseline_analysis(args.folder)

        contact_analysis(args.folder)

    else:

        parser.error("Use --folder or --all")


if __name__ == "__main__":
    main()