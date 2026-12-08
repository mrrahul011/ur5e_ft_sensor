
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--folder",
        required=True
    )

    parser.add_argument(
        "--show",
        action="store_true"
    )

    args = parser.parse_args()

    folder = Path(args.folder)

    df = pd.read_csv(folder / "data.csv")

    with open(folder / "config.json") as f:
        config = json.load(f)

    plots = folder / "plots"
    plots.mkdir(exist_ok=True)

    t = df["time_s"].to_numpy()

    experiment = df[
        df["recording_phase"] == "experiment"
    ].copy()

    if experiment.empty:
        raise RuntimeError("No experiment data recorded")

    contact = experiment[
        experiment["state"].isin([3, 4, 5, 6])
    ]

    force_control = experiment[
        experiment["state"].isin([4, 5])
    ]

    search = experiment[
        experiment["state"] == 5
    ].copy()

    def save(fig, name):

        fig.tight_layout()

        fig.savefig(
            plots / f"{name}.png",
            dpi=200,
            bbox_inches="tight"
        )

        if not args.show:
            plt.close(fig)

    def state_markers(ax):

        transitions = experiment[
            experiment["state"].ne(
                experiment["state"].shift()
            )
        ]

        for _, row in transitions.iterrows():

            ax.axvline(
                row["time_s"],
                linestyle="--",
                alpha=0.3
            )

    # ==========================================
    # 01: FORCE COMPONENTS
    # ==========================================

    fig, axes = plt.subplots(
        3, 1,
        figsize=(12, 9),
        sharex=True
    )

    for ax, col, label in zip(
        axes,
        ["fx_n", "fy_n", "fz_n"],
        ["Fx", "Fy", "Fz"]
    ):

        ax.plot(t, df[col], label=label)
        ax.set_ylabel("Force [N]")
        ax.legend()
        ax.grid(True)
        state_markers(ax)

    axes[-1].set_xlabel("Time [s]")
    fig.suptitle("TCP force components")

    save(fig, "01_force_components")

    # ==========================================
    # 02: TORQUE COMPONENTS
    # ==========================================

    fig, axes = plt.subplots(
        3, 1,
        figsize=(12, 9),
        sharex=True
    )

    for ax, col, label in zip(
        axes,
        ["tx_nm", "ty_nm", "tz_nm"],
        ["Tx", "Ty", "Tz"]
    ):

        ax.plot(t, df[col], label=label)
        ax.set_ylabel("Torque [Nm]")
        ax.legend()
        ax.grid(True)
        state_markers(ax)

    axes[-1].set_xlabel("Time [s]")
    fig.suptitle("TCP torque components")

    save(fig, "02_torque_components")

    # ==========================================
    # 03: FORCE REGULATION
    # ==========================================

    fig, ax = plt.subplots(figsize=(12, 5))

    ax.plot(t, df["fz_n"], label="Measured Fz")

    target = np.where(
        df["state"].isin([4, 5]),
        config["target_force"],
        np.nan
    )

    ax.plot(
        t,
        target,
        "--",
        label="Target reaction force"
    )

    ax.axhline(
        config["max_force_z"],
        linestyle=":",
        label="Axial process limit"
    )

    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Force [N]")
    ax.set_title("Axial force regulation")
    ax.grid(True)
    ax.legend()

    state_markers(ax)

    save(fig, "03_force_regulation")

    # ==========================================
    # 04: XY SPIRAL TRAJECTORY
    # ==========================================

    if not search.empty:

        x0 = search["x_m"].iloc[0]
        y0 = search["y_m"].iloc[0]

        x = (search["x_m"] - x0) * 1000
        y = (search["y_m"] - y0) * 1000

        pitch = config["spiral_pitch"] * 1000
        max_radius = config["spiral_max_radius"] * 1000

        b = pitch / (2 * np.pi)

        theta = np.linspace(
            0,
            max_radius / b,
            5000
        )

        r = b * theta

        fig, ax = plt.subplots(figsize=(8, 8))

        ax.plot(
            r * np.cos(theta),
            r * np.sin(theta),
            "--",
            alpha=0.5,
            label="Nominal full spiral"
        )

        ax.plot(x, y, label="Actual TCP path")

        ax.scatter(
            x.iloc[0],
            y.iloc[0],
            label="Start"
        )

        ax.scatter(
            x.iloc[-1],
            y.iloc[-1],
            label="End"
        )

        ax.set_xlabel("X displacement [mm]")
        ax.set_ylabel("Y displacement [mm]")
        ax.set_title("Spiral search trajectory")
        ax.set_aspect("equal")
        ax.grid(True)
        ax.legend()

        save(fig, "04_spiral_trajectory")

    # ==========================================
    # 05: TCP DISPLACEMENT
    # ==========================================

    fig, ax = plt.subplots(figsize=(12, 5))

    reference = experiment.iloc[0]

    for axis in ["x", "y", "z"]:

        col = f"{axis}_m"

        displacement = (
            df[col] - reference[col]
        ) * 1000

        ax.plot(
            t,
            displacement,
            label=axis.upper()
        )

    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Displacement [mm]")
    ax.set_title("TCP displacement")
    ax.grid(True)
    ax.legend()

    state_markers(ax)

    save(fig, "05_tcp_displacement")

    # ==========================================
    # 06: TCP VELOCITY
    # ==========================================

    fig, ax = plt.subplots(figsize=(12, 5))

    for axis in ["x", "y", "z"]:

        ax.plot(
            t,
            df[f"v{axis}_m_s"] * 1000,
            label=f"V{axis}"
        )

    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Velocity [mm/s]")
    ax.set_title("TCP linear velocity")
    ax.grid(True)
    ax.legend()

    state_markers(ax)

    save(fig, "06_tcp_velocity")

    # ==========================================
    # 07: RESULTANT FORCE AND TORQUE
    # ==========================================

    fig, axes = plt.subplots(
        2, 1,
        figsize=(12, 7),
        sharex=True
    )

    axes[0].plot(t, df["force_norm_n"])
    axes[0].set_ylabel("Force [N]")
    axes[0].set_title("Resultant force")

    axes[1].plot(t, df["torque_norm_nm"])
    axes[1].set_ylabel("Torque [Nm]")
    axes[1].set_title("Resultant torque")
    axes[1].set_xlabel("Time [s]")

    for ax in axes:
        ax.grid(True)
        state_markers(ax)

    save(fig, "07_resultant_loads")

    # ==========================================
    # 08: EXPERIMENT STATES
    # ==========================================

    fig, axes = plt.subplots(
        2, 1,
        figsize=(12, 6),
        sharex=True
    )

    axes[0].step(
        t, df["state"], where="post"
    )

    axes[0].set_ylabel("State")

    axes[1].step(
        t, df["fault"], where="post"
    )

    axes[1].set_ylabel("Fault code")
    axes[1].set_xlabel("Time [s]")

    for ax in axes:
        ax.grid(True)

    save(fig, "08_experiment_states")

    # ==========================================
    # 09: SPIRAL RADIUS
    # ==========================================

    if not search.empty:

        actual_radius = np.sqrt(
            (search["x_m"] - x0)**2
            + (search["y_m"] - y0)**2
        ) * 1000

        fig, ax = plt.subplots(figsize=(12, 5))

        ax.plot(
            search["time_s"],
            search["spiral_radius_mm"],
            "--",
            label="Commanded radius"
        )

        ax.plot(
            search["time_s"],
            actual_radius,
            label="Actual radius"
        )

        ax.set_xlabel("Time [s]")
        ax.set_ylabel("Radius [mm]")
        ax.grid(True)
        ax.legend()

        save(fig, "09_spiral_radius")

    # ==========================================
    # NUMERICAL RESULTS
    # ==========================================

    metrics = {
        "mode": config["mode"],
        "samples": len(df),
        "duration_s": float(t[-1] - t[0]),
        "peak_force_n": float(
            df["force_norm_n"].max()
        ),
        "peak_abs_fz_n": float(
            df["fz_n"].abs().max()
        ),
        "peak_torque_nm": float(
            df["torque_norm_nm"].max()
        ),
        "final_state": int(
            experiment["state"].iloc[-1]
        ),
        "fault_code": int(
            experiment["fault"].iloc[-1]
        ),
        "hole_entry_observed": bool(
            (experiment["state"] == 6).any()
        )
    }

    if len(t) > 1 and t[-1] > t[0]:

        metrics["effective_frequency_hz"] = float(
            (len(t) - 1) / (t[-1] - t[0])
        )

    if not force_control.empty:

        error = (
            force_control["fz_n"]
            - config["target_force"]
        )

        metrics.update({
            "mean_fz_n": float(
                force_control["fz_n"].mean()
            ),
            "std_fz_n": float(
                force_control["fz_n"].std()
            ),
            "force_rmse_n": float(
                np.sqrt(np.mean(error**2))
            ),
            "force_mae_n": float(
                np.mean(np.abs(error))
            ),
            "force_within_tolerance_pct": float(
                (
                    np.abs(error)
                    <= config["force_tolerance"]
                ).mean() * 100
            )
        })

    if not contact.empty:

        metrics["max_downward_displacement_mm"] = float(
            (
                contact["z_m"].iloc[0]
                - experiment["z_m"].min()
            ) * 1000
        )

    if not search.empty:

        metrics["search_duration_s"] = float(
            search["time_s"].iloc[-1]
            - search["time_s"].iloc[0]
        )

        metrics["max_search_radius_mm"] = float(
            actual_radius.max()
        )

    with open(folder / "metrics.json", "w") as f:
        json.dump(metrics, f, indent=4)

    print("\nEXPERIMENT RESULTS")
    print("-" * 45)

    for key, value in metrics.items():

        if isinstance(value, float):
            print(f"{key:35s}: {value:.4f}")
        else:
            print(f"{key:35s}: {value}")

    print(f"\nPlots saved to: {plots}")

    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
