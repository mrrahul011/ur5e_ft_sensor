import argparse
import json
import socket
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd

from rtde_receive import RTDEReceiveInterface


ROOT = Path(__file__).resolve().parent

CFG = json.loads(
    (ROOT / "config.json").read_text()
)

DIRECTION = np.asarray(
    CFG["approach_direction"], dtype=float
)

assert DIRECTION.shape == (3,)
assert np.isfinite(DIRECTION).all()
assert np.linalg.norm(DIRECTION) > 0

DIRECTION /= np.linalg.norm(DIRECTION)

STATUS_NAMES = {
    0: "INITIALISED",
    10: "ZEROING",
    11: "ZEROED",
    20: "APPROACH",
    21: "CONTACT_TRIGGER",
    22: "DISPLACEMENT_LIMIT",
    23: "TIMEOUT",
    24: "FORCE_ABORT",
    25: "TORQUE_ABORT",
    26: "LATERAL_ABORT",
    30: "CONTACT_COMPLETE",
    31: "NO_CONTACT_COMPLETE",
    32: "ABORTED"
}

VARIABLES = [
    "timestamp",
    "actual_TCP_pose",
    "actual_TCP_speed",
    "actual_TCP_force",
    "safety_status_bits",
    "output_int_register_36",
    "output_double_register_36",
    "output_double_register_37",
    "output_double_register_38"
]


def safety_status_ok(bits):
    bits = int(bits)
    # Only permit bit 11 after firmware and 3PE verification.
    allowed = 0x803 if CFG.get("verified_3pe_status_bit", False) is True else 0x003
    return (bits & 0x03) in (1, 2) and (bits & ~allowed) == 0


def validate_config():

    limits = {
        "approach_velocity_m_s": (0, 0.002),
        "max_displacement_m": (0, 0.100),
        "dry_run_displacement_m": (0, 0.001),
        "timeout_s": (0, 120),
        "contact_threshold_n": (0, 10),
        "acceleration_m_s2": (0, 0.05),
        "stop_deceleration_m_s2": (0, 0.5),
        "abort_force_n": (0, 15),
        "abort_lateral_force_n": (0, 8),
        "abort_torque_nm": (0, 1)
    }

    for key, (lower, upper) in limits.items():

        value = float(CFG[key])

        if not np.isfinite(value):
            raise ValueError(f"Invalid parameter: {key}")

        if not lower < value <= upper:
            raise ValueError(
                f"{key} outside commissioning limits"
            )

    if CFG["contact_threshold_n"] >= CFG["abort_force_n"]:
        raise ValueError("Invalid contact/abort thresholds")

    if CFG["baseline_duration_s"] < 5:
        raise ValueError("Baseline must be at least 5 s")


def send_script(script):

    if not script.endswith("\n"):
        script += "\n"

    with socket.create_connection(
        (CFG["robot_ip"], CFG["script_port"]),
        timeout=3.0
    ) as sock:

        sock.sendall(script.encode("utf-8"))

    print("[URScript] Program transmitted")


def read_sample(robot, start_position, start_time):

    timestamp = robot.getTimestamp()

    pose = np.asarray(
        robot.getActualTCPPose()
    )

    velocity = np.asarray(
        robot.getActualTCPSpeed()
    )

    wrench = np.asarray(
        robot.getActualTCPForce()
    )

    delta = pose[:3] - start_position

    return {
        "robot_time": timestamp,
        "time_s": timestamp - start_time,

        "x_m": pose[0],
        "y_m": pose[1],
        "z_m": pose[2],

        "rx_rad": pose[3],
        "ry_rad": pose[4],
        "rz_rad": pose[5],

        "vx_m_s": velocity[0],
        "vy_m_s": velocity[1],
        "vz_m_s": velocity[2],

        "wx_rad_s": velocity[3],
        "wy_rad_s": velocity[4],
        "wz_rad_s": velocity[5],

        "fx_n": wrench[0],
        "fy_n": wrench[1],
        "fz_n": wrench[2],

        "tx_nm": wrench[3],
        "ty_nm": wrench[4],
        "tz_nm": wrench[5],

        "force_norm_n": np.linalg.norm(wrench[:3]),
        "torque_norm_nm": np.linalg.norm(wrench[3:]),

        "contact_force_n": -np.dot(
            wrench[:3], DIRECTION
        ),

        "displacement_mm": (
            np.dot(delta, DIRECTION) * 1000
        ),

        "velocity_mm_s": (
            np.dot(velocity[:3], DIRECTION) * 1000
        ),

        "speed_mm_s": (
            np.linalg.norm(velocity[:3]) * 1000
        ),

        "status": robot.getOutputIntRegister(36),

        "trigger_displacement_m":
            robot.getOutputDoubleRegister(36),

        "trigger_force_n":
            robot.getOutputDoubleRegister(37),

        "stop_displacement_m":
            robot.getOutputDoubleRegister(38),

        "safety_bits": robot.getSafetyStatusBits()
    }


def record(robot, duration, motion=False):

    rows = []

    start_position = np.asarray(
        robot.getActualTCPPose()[:3]
    )

    start_time = robot.getTimestamp()

    wall_start = time.monotonic()
    last_timestamp = None
    last_print = 0
    active_seen = False
    terminal_time = None

    try:

        while time.monotonic() - wall_start < duration:

            cycle = robot.initPeriod()

            sample = read_sample(
                robot,
                start_position,
                start_time
            )

            # Ignore repeated RTDE timestamps.
            if sample["robot_time"] != last_timestamp:

                rows.append(sample)
                last_timestamp = sample["robot_time"]

            status = sample["status"]

            if status == 20:
                active_seen = True

            if motion and active_seen:

                if status in (30, 31, 32):

                    if terminal_time is None:
                        terminal_time = time.monotonic()

                    if (
                        time.monotonic() - terminal_time
                        >= CFG["post_contact_duration_s"]
                    ):
                        break

            now = time.monotonic()

            if now - last_print >= 0.5:

                print(
                    f"F={sample['contact_force_n']:7.2f} N | "
                    f"D={sample['displacement_mm']:7.3f} mm | "
                    f"V={sample['velocity_mm_s']:6.3f} mm/s | "
                    f"{STATUS_NAMES.get(status, status)}"
                )

                last_print = now

            # Bits 0 and 1 represent normal/reduced mode.
            # Unexpected safety status requires inspection.
            if not safety_status_ok(sample["safety_bits"]):

                print(
                    "[WARNING] Unexpected robot safety status. "
                    "Inspect the teach pendant."
                )

                break

            robot.waitPeriod(cycle)

    except KeyboardInterrupt:

        print(
            "\n[WARNING] Logging interrupted. "
            "This does not cancel robot-side motion. "
            "Use the pendant to stop if necessary."
        )

    return pd.DataFrame(rows)


def stationary_check(robot):

    speeds = []

    end = time.monotonic() + 1.0

    while time.monotonic() < end:

        speeds.append(
            np.linalg.norm(
                robot.getActualTCPSpeed()[:3]
            )
        )

        time.sleep(0.01)

    if max(speeds) > 0.0002:
        raise RuntimeError("Robot is not stationary")


def zero_sensor(robot):

    stationary_check(robot)

    script = (
        ROOT / "scripts/zero_sensor.script"
    ).read_text()

    send_script(script)

    deadline = time.monotonic() + 5.0
    zeroing_seen = False

    while time.monotonic() < deadline:

        status = robot.getOutputIntRegister(36)

        if status == 10:
            zeroing_seen = True

        if zeroing_seen and status == 11:
            print("[OK] Sensor zeroing acknowledged")
            return

        time.sleep(0.01)

    raise RuntimeError("Sensor zeroing not acknowledged")


def validate_baseline(df):

    if len(df) < 100:
        return False

    if not df["safety_bits"].map(safety_status_ok).all():
        return False

    forces = df[["fx_n", "fy_n", "fz_n"]]
    torques = df[["tx_nm", "ty_nm", "tz_nm"]]

    print("\nForce means [N]:")
    print(forces.mean())

    print("\nForce standard deviations [N]:")
    print(forces.std())

    print("\nTorque means [Nm]:")
    print(torques.mean())

    print("\nTorque standard deviations [Nm]:")
    print(torques.std())

    projected = df["contact_force_n"]

    bias_ok = (
        np.linalg.norm(forces.mean())
        <= CFG["max_baseline_mean_n"]
    )

    noise_ok = (
        forces.std().max()
        <= CFG["max_baseline_std_n"]
    )

    threshold_ok = (
        abs(projected.mean()) + 6 * projected.std()
        < CFG["contact_threshold_n"]
    )

    stationary = df["speed_mm_s"].max() < 0.2

    torque_ok = (
        df["torque_norm_nm"].max()
        < CFG["abort_torque_nm"] * 0.5
    )

    duration_ok = (
        df["time_s"].max()
        >= CFG["baseline_duration_s"] - 0.2
    )

    passed = all([
        bias_ok,
        noise_ok,
        threshold_ok,
        stationary,
        torque_ok,
        duration_ok
    ])

    print(
        "\nBASELINE:",
        "PASS" if passed else "FAIL"
    )

    return passed


def build_motion_script(mode):

    script = (
        ROOT / "scripts/contact_detection.script"
    ).read_text()

    max_distance = CFG["max_displacement_m"]
    timeout = CFG["timeout_s"]

    if mode == "dry-run":

        max_distance = CFG["dry_run_displacement_m"]

        timeout = min(
            timeout,
            max_distance /
            CFG["approach_velocity_m_s"] + 1.0
        )

    parameters = {
        "DX": DIRECTION[0],
        "DY": DIRECTION[1],
        "DZ": DIRECTION[2],

        "VELOCITY": CFG["approach_velocity_m_s"],
        "THRESHOLD": CFG["contact_threshold_n"],
        "MAX_DISTANCE": max_distance,
        "TIMEOUT": timeout,

        "ACCELERATION": CFG["acceleration_m_s2"],
        "DECELERATION": CFG["stop_deceleration_m_s2"],

        "ABORT_FORCE": CFG["abort_force_n"],
        "ABORT_TORQUE": CFG["abort_torque_nm"],
        "ABORT_LATERAL": CFG["abort_lateral_force_n"],

        "POST_DURATION": CFG["post_contact_duration_s"]
    }

    for name, value in parameters.items():

        script = script.replace(
            f"@{name}@",
            f"{float(value):.9f}"
        )

    if "@" in script:
        raise RuntimeError("Unresolved script parameter")

    return script


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mode",
        choices=[
            "inspect",
            "baseline",
            "dry-run",
            "contact"
        ],
        default="inspect"
    )

    parser.add_argument(
        "--trial",
        type=int,
        default=1
    )

    args = parser.parse_args()

    validate_config()

    robot = RTDEReceiveInterface(
        CFG["robot_ip"],
        CFG["rtde_frequency"],
        VARIABLES,
        False,
        True
    )

    try:

        print("\nCurrent TCP pose:")
        print(robot.getActualTCPPose())

        print("\nCurrent TCP wrench:")
        print(robot.getActualTCPForce())

        print("\nApproach direction in base frame:")
        print(DIRECTION)

        print("\nSafety status bits:")
        print(robot.getSafetyStatusBits())

        if args.mode == "inspect":
            return

        stamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        output = (
            ROOT / "results" /
            f"{args.mode}_{args.trial:03d}_{stamp}"
        )

        output.mkdir(parents=True)

        (output / "config.json").write_text(
            json.dumps(CFG, indent=4)
        )

        stationary_check(robot)

        if not safety_status_ok(robot.getSafetyStatusBits()):
            raise RuntimeError(
                "Robot safety status not suitable"
            )

        print(
            "\nVerify robot stationary, payload correct, "
            "no external contact and no other program running."
        )

        if input("Type ZERO to tare the sensor: ") != "ZERO":
            return

        zero_sensor(robot)

        baseline = record(
            robot,
            CFG["baseline_duration_s"]
        )

        baseline.to_csv(
            output / "baseline.csv",
            index=False
        )

        baseline_ok = validate_baseline(baseline)

        if not baseline_ok:
            print("Experiment blocked by baseline validation")
            return

        if args.mode == "baseline":
            return

        print("\nMODE:", args.mode)
        print("DIRECTION:", DIRECTION)
        print("VELOCITY:", CFG["approach_velocity_m_s"])

        if args.mode == "dry-run":

            print(
                "Verify at least 10 mm of free space "
                "along the commanded direction."
            )

        else:

            print(
                "Verify dry-run already passed, "
                "surface position, test-object clearance, "
                "and operator at teach pendant."
            )

        if input("Type APPROACH to move: ") != "APPROACH":
            return

        stationary_check(robot)

        if not safety_status_ok(robot.getSafetyStatusBits()):
            raise RuntimeError("Safety status changed")

        wrench_now = np.asarray(
            robot.getActualTCPForce()
        )

        if np.linalg.norm(wrench_now[:3]) > 2.0:
            raise RuntimeError(
                "Unexpected force before approach"
            )

        script = build_motion_script(args.mode)

        (output / "executed.script").write_text(script)

        send_script(script)

        df = record(
            robot,
            CFG["timeout_s"] +
            CFG["post_contact_duration_s"] + 5.0,
            motion=True
        )

        df.to_csv(
            output / "telemetry.csv",
            index=False
        )

        print("\nResults saved to:", output)

        if not df.empty:

            final_status = int(
                df["status"].iloc[-1]
            )

            print(
                "Final status:",
                STATUS_NAMES.get(final_status, final_status)
            )

            if final_status not in (30, 31, 32):
                print(
                    "Completion unconfirmed. "
                    "Inspect robot before any further command."
                )

    finally:

        robot.disconnect()


if __name__ == "__main__":
    main()