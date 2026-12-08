
import argparse
import json
import re
import socket
import secrets
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd
import rtde_receive


ROOT = Path(__file__).resolve().parent

SETTLE_MODE_IDS = {
    "average": 0,         # force mode, windowed mean/std check
    "timed_force": 1,     # force mode, fixed wait, then mean-in-band check
    "timed_position": 2,  # no force mode, fixed wait, spiral in position control
    "regulated_position": 3,  # no UR force mode; own slow Z force loop
}

MODE_IDS = {
    "force_hold": 0,
    "flat_spiral": 1,
    "hole_search": 2,
}

STATES = {
    0: "IDLE",
    1: "INITIALISING",
    2: "APPROACH",
    3: "CONTACT",
    4: "FORCE_CONTROL",
    5: "SPIRAL_SEARCH",
    6: "HOLE_ENTRY",
    7: "COMPLETED",
    8: "FORCE_SETTLING",
    9: "HOLE_ENTRY_CANDIDATE",
    99: "ABORTED",
    101: "COMMUNICATION_TEST_1",
    102: "COMMUNICATION_TEST_2",
    103: "COMMUNICATION_TEST_COMPLETE",
    104: "SCRIPT_DIAGNOSTIC_COMPLETE",
    105: "ZERO_DIAGNOSTIC_COMPLETE",
}

FAULTS = {
    0: "No fault",
    10: "Individual force limit exceeded",
    11: "Resultant force limit exceeded",
    12: "Torque limit exceeded",
    13: "Axial displacement limit exceeded",
    14: "Lateral displacement limit exceeded",
    20: "Surface not reached within approach_max_distance - start closer",
    21: "Approach timeout",
    22: "Force regulation failed to stabilise",
    23: "Spiral search timeout",
    24: "Hole not found",
    25: "Pre-zero baseline rejected",
    26: "Post-zero baseline rejected",
    27: "Settle bypass: mean force outside band after wait",
    28: "Force oscillation during hold (window std too high)",
}


# ==========================================
# LOAD CONFIGURATION
# ==========================================

CONFIG_DEFAULTS = {
    "spiral_acceleration": 0.02,
    "hole_onset_depth": 0.0002,
    "hole_force_drop": 2.5,
    "hole_onset_duration": 0.02,
    "hole_confirm_timeout": 1.0,
    "baseline_force_limit": 5.0,
    "baseline_torque_limit": 0.2,
    "post_zero_force_limit": 1.0,
    "post_zero_torque_limit": 0.1,
    "force_mode_gain_scaling": None,
    "settle_mode": "average",
    "settle_window": 0.5,
    "settle_max_std": 1.0,
    "settle_bypass_wait": 10.0,
    "settle_bypass_tolerance": 2.0,
    "settle_consecutive_windows": 3,
    "hold_max_std": 1.5,
    "regulation_gain": 0.00002,
    "regulation_max_speed": 0.0003,
    "regulation_filter_time": 0.02,
}


def load_config():

    with open(ROOT / "config.json") as f:
        config = json.load(f)

    for key, value in CONFIG_DEFAULTS.items():
        config.setdefault(key, value)

    return config


def validate_config(config):

    c = config

    checks = [
        (c["mode"] in MODE_IDS, "unknown mode"),
        (c["settle_mode"] in SETTLE_MODE_IDS,
         f"settle_mode must be one of {list(SETTLE_MODE_IDS)}"),
        (0.1 <= c["settle_window"] <= 2.0,
         "settle_window outside 0.1-2.0 s"),
        (c["settle_window"] < c["force_settle_timeout"],
         "settle_window must be shorter than force_settle_timeout"),
        (0 < c["settle_max_std"] <= 3.0,
         "settle_max_std outside 0-3 N"),
        (isinstance(c["settle_consecutive_windows"], int)
         and 1 <= c["settle_consecutive_windows"] <= 10,
         "settle_consecutive_windows must be an integer 1-10"),
        (c["settle_window"] * (c["settle_consecutive_windows"] + 1)
         < c["force_settle_timeout"],
         "force_settle_timeout too short for the required settle windows"),
        (0 < c["hold_max_std"] <= 5.0,
         "hold_max_std outside 0-5 N"),
        # ~56 N/mm contact stiffness: 5e-5 m/s/N gives ~2.8 rad/s loop
        # bandwidth; keep it well below that to stay clear of oscillation.
        (0 < c["regulation_gain"] <= 0.00005,
         "regulation_gain outside 0-5e-5 m/s per N"),
        (0 < c["regulation_max_speed"] <= 0.0005,
         "regulation_max_speed outside 0-0.5 mm/s"),
        (0 <= c["regulation_filter_time"] <= 0.1,
         "regulation_filter_time outside 0-0.1 s"),
        (0 < c["settle_bypass_wait"] <= 30.0,
         "settle_bypass_wait outside 0-30 s"),
        (0 < c["settle_bypass_tolerance"] < c["target_force"],
         "settle_bypass_tolerance must be below target_force"),
        (0 < c["force_mode_damping"] <= 1.0,
         "force_mode_damping must be in (0, 1]"),
        (0 < c["post_zero_force_limit"] < c["contact_threshold"] / 2,
         "post_zero_force_limit must be < half the contact threshold"),
        (c["contact_threshold"] < c["max_force_z"],
         "contact_threshold must be below max_force_z"),
        (c["target_force"] + c["force_tolerance"] < c["max_force_z"],
         "target_force + tolerance must be below max_force_z"),
        (0 < c["hole_force_drop"] < c["target_force"],
         "hole_force_drop must be between 0 and target_force"),
        (0 < c["hole_onset_depth"] < c["hole_entry_depth"]
         < c["max_axial_displacement"],
         "need hole_onset_depth < hole_entry_depth < max_axial_displacement"),
        (0 < c["spiral_pitch"] < c["spiral_max_radius"],
         "spiral_pitch must be below spiral_max_radius"),
        (0 < c["spiral_velocity"] <= 0.002,
         "spiral_velocity outside 0-2 mm/s"),
        (0 < c["max_axial_velocity"] <= 0.005,
         "max_axial_velocity outside 0-5 mm/s"),
        (0 < c["approach_velocity"] <= 0.002,
         "approach_velocity outside 0-2 mm/s"),
    ]

    # Hole confirmation must allow time to sink entry_depth at the Z speed
    # the selected mode can actually reach.
    descent = (
        c["regulation_max_speed"]
        if c["settle_mode"] == "regulated_position"
        else c["max_axial_velocity"]
    )
    needed = c["hole_entry_depth"] / descent + c["hole_entry_duration"]
    checks.append((
        c["hole_confirm_timeout"] >= 1.3 * needed,
        f"hole_confirm_timeout must be >= {1.3 * needed:.2f} s "
        f"(sinking {c['hole_entry_depth'] * 1000:.2f} mm at "
        f"{descent * 1000:.2f} mm/s)"
    ))

    gain = c["force_mode_gain_scaling"]
    checks.append((
        gain is None or 0 < gain <= 2,
        "force_mode_gain_scaling must be null or in (0, 2]"
    ))

    # Spiral path length ~ pi R^2 / pitch; it must fit inside the timeout.
    path = np.pi * c["spiral_max_radius"] ** 2 / c["spiral_pitch"]
    checks.append((
        path / c["spiral_velocity"] < 0.9 * c["spiral_timeout"],
        f"spiral needs ~{path / c['spiral_velocity']:.0f} s, "
        f"spiral_timeout is {c['spiral_timeout']} s"
    ))

    errors = [msg for ok, msg in checks if not ok]

    if errors:
        raise ValueError(
            "Invalid configuration:\n  - " + "\n  - ".join(errors)
        )


# ==========================================
# GENERATE URSCRIPT
# ==========================================

def generate_script(config):

    template_path = ROOT / "spiral_search.script"

    template = template_path.read_text()

    params = dict(config)
    params["mode_id"] = MODE_IDS[config["mode"]]
    params["settle_mode_id"] = SETTLE_MODE_IDS[config["settle_mode"]]
    params["diagnostic_id"] = config.get("diagnostic_id", 0)
    params["run_token"] = config["run_token"]

    # force_mode_set_gain_scaling() is not available on every PolyScope
    # version; only emit it when explicitly configured.
    gain = config.get("force_mode_gain_scaling")
    params["gain_scaling_line"] = (
        f"        force_mode_set_gain_scaling({gain})"
        if gain is not None else
        "        # force_mode_set_gain_scaling not used"
    )

    def replace(match):

        key = match.group(1)

        if key not in params:
            raise KeyError(
                f"Missing script parameter: {key}"
            )

        value = params[key]

        # URScript may not parse exponent notation (e.g. 2e-05):
        # always emit plain decimals for floats.
        if isinstance(value, float):
            text = f"{value:.10f}".rstrip("0")
            return text + "0" if text.endswith(".") else text

        return str(value)

    script = re.sub(
        r"\{\{(\w+)\}\}",
        replace,
        template
    )

    if "{{" in script or "}}" in script:
        raise RuntimeError(
            "Unresolved URScript placeholders"
        )

    # Script must start directly with "def" for the secondary interface.
    return script.strip() + "\n"


# ==========================================
# SEND URSCRIPT
# ==========================================

def send_script(ip, port, script):

    with socket.create_connection(
        (ip, port),
        timeout=5
    ) as sock:

        sock.sendall(script.encode("utf-8"))


# ==========================================
# SOFTWARE STOP REQUEST
# ==========================================

def request_stop(config):

    script = """
def process_stop():
    end_force_mode()
    stopl(0.5)
end
"""

    try:

        send_script(
            config["robot_ip"],
            config["script_port"],
            script
        )

        print("[STOP] Software stop request transmitted.")
        print("[STOP] Confirm actual robot stop.")

    except Exception as exc:

        print(f"[STOP FAILED] {exc}")
        print("Use the robot's physical stop controls.")


# ==========================================
# RTDE DATA ACQUISITION
# ==========================================

def acquire_sample(rtde):

    timestamp = rtde.getTimestamp()

    wrench = rtde.getActualTCPForce()
    pose = rtde.getActualTCPPose()
    speed = rtde.getActualTCPSpeed()

    state = rtde.getOutputIntRegister(36)
    fault = rtde.getOutputIntRegister(37)
    radius = rtde.getOutputIntRegister(38)
    hole = rtde.getOutputIntRegister(40)
    settle_mean = rtde.getOutputIntRegister(41)
    settle_std = rtde.getOutputIntRegister(42)

    return {

        "timestamp": timestamp,

        # Force
        "fx_n": wrench[0],
        "fy_n": wrench[1],
        "fz_n": wrench[2],

        # Torque
        "tx_nm": wrench[3],
        "ty_nm": wrench[4],
        "tz_nm": wrench[5],

        # Resultant loads
        "force_norm_n": np.linalg.norm(wrench[:3]),
        "torque_norm_nm": np.linalg.norm(wrench[3:]),

        # TCP pose
        "x_m": pose[0],
        "y_m": pose[1],
        "z_m": pose[2],

        "rx_rad": pose[3],
        "ry_rad": pose[4],
        "rz_rad": pose[5],

        # TCP velocity
        "vx_m_s": speed[0],
        "vy_m_s": speed[1],
        "vz_m_s": speed[2],

        "wx_rad_s": speed[3],
        "wy_rad_s": speed[4],
        "wz_rad_s": speed[5],

        # Experiment information
        "state": state,
        "run_token": rtde.getOutputIntRegister(39),
        "fault": fault,

        "spiral_radius_mm": radius / 1000.0,
        "hole_found": hole,
        "settle_mean_fz_n": settle_mean / 1000.0,
        "settle_std_fz_n": settle_std / 1000.0,

        # Robot status
        "robot_mode": rtde.getRobotMode(),
        "safety_mode": rtde.getSafetyMode(),
        "runtime_state": rtde.getRuntimeState(),
    }


# ==========================================
# RECORD DATA FOR FIXED DURATION
# ==========================================

def record_duration(rtde, rows, duration, phase):

    start = time.monotonic()

    last_timestamp = (
        rows[-1]["timestamp"] if rows else None
    )

    last_fresh = time.monotonic()

    while time.monotonic() - start < duration:

        if not rtde.isConnected():
            raise ConnectionError("RTDE disconnected")

        sample = acquire_sample(rtde)

        if sample["timestamp"] != last_timestamp:

            sample["recording_phase"] = phase

            rows.append(sample)

            last_timestamp = sample["timestamp"]
            last_fresh = time.monotonic()

        elif time.monotonic() - last_fresh > 0.5:

            raise TimeoutError("RTDE data is stale")

        time.sleep(0.0005)


# ==========================================
# BASELINE VALIDATION
# ==========================================

def validate_baseline(rows, config):

    df = pd.DataFrame(rows)

    if df.empty:
        raise RuntimeError("No baseline samples")

    force_cols = ["fx_n", "fy_n", "fz_n"]
    torque_cols = ["tx_nm", "ty_nm", "tz_nm"]

    print("\nPRE-ZEROING BASELINE (host-side sanity check)")
    print("-" * 50)

    for col in force_cols + torque_cols:

        print(
            f"{col:8s} | "
            f"Mean={df[col].mean():8.4f} | "
            f"Std={df[col].std():8.4f} | "
            f"Peak={df[col].abs().max():8.4f}"
        )

    force_limit = config.get(
        "baseline_force_limit", 2.0
    )

    torque_limit = config.get(
        "baseline_torque_limit", 0.2
    )

    peak_force = df["force_norm_n"].max()
    peak_torque = df["torque_norm_nm"].max()

    print(f"\nPeak resultant force: {peak_force:.3f} N")
    print(f"Peak resultant torque: {peak_torque:.3f} Nm")

    if peak_force > force_limit:

        raise RuntimeError(
            f"Baseline force {peak_force:.3f} N "
            f"exceeds {force_limit:.3f} N. "
            "Check external contact and payload."
        )

    if peak_torque > torque_limit:

        raise RuntimeError(
            f"Baseline torque {peak_torque:.3f} Nm "
            f"exceeds {torque_limit:.3f} Nm."
        )

    linear_speed = np.linalg.norm(
        df[["vx_m_s", "vy_m_s", "vz_m_s"]].to_numpy(),
        axis=1
    )

    angular_speed = np.linalg.norm(
        df[["wx_rad_s", "wy_rad_s", "wz_rad_s"]].to_numpy(),
        axis=1
    )

    if linear_speed.max() > 0.0005:
        raise RuntimeError("Robot is not stationary")

    if angular_speed.max() > 0.005:
        raise RuntimeError("Robot orientation is changing")

    print("[PASS] Pre-zeroing baseline accepted")


# ==========================================
# HOST TIMEOUT
# ==========================================

def calculate_host_timeout(config):

    if config["settle_mode"] in ("average", "regulated_position"):
        settle_time = config["force_settle_timeout"]
    else:
        settle_time = (
            config["settle_bypass_wait"] + 2 * config["settle_window"]
        )

    timeout = (
        config["approach_timeout"]
        + settle_time
        + config["post_stop_monitor_duration"]
        + 15.0
    )

    if config["mode"] == "force_hold":

        timeout += config["force_hold_duration"]

    else:

        timeout += (
            config["spiral_timeout"]
            + config["force_hold_duration"]
            + config["hole_confirm_timeout"] * 10
        )

    return timeout


# ==========================================
# SAVE RESULTS
# ==========================================

def save_results(rows, folder):

    if not rows:

        print("No data recorded.")
        return

    df = pd.DataFrame(rows)

    df["time_s"] = (
        df["timestamp"] - df["timestamp"].iloc[0]
    )

    csv_path = folder / "data.csv"

    df.to_csv(csv_path, index=False)

    duration = df["time_s"].iloc[-1]

    frequency = (
        (len(df) - 1) / duration
        if duration > 0 else 0
    )

    print("\nACQUISITION SUMMARY")
    print("-" * 50)

    print(f"Samples: {len(df)}")
    print(f"Duration: {duration:.3f} s")
    print(f"Effective rate: {frequency:.2f} Hz")
    print(f"Peak force: {df['force_norm_n'].max():.3f} N")
    print(f"Peak torque: {df['torque_norm_nm'].max():.3f} Nm")
    print(f"Results: {folder}")


# ==========================================
# MAIN
# ==========================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mode",
        choices=MODE_IDS.keys(),
        default=None
    )

    parser.add_argument(
        "--execute",
        action="store_true"
    )

    parser.add_argument(
        "--settle-mode",
        choices=SETTLE_MODE_IDS.keys(),
        default=None,
        help="override settle_mode from config.json"
    )

    parser.add_argument("--diagnostic", choices=["compile", "zero"])
    args = parser.parse_args()

    config = load_config()

    if args.mode is not None:

        config["mode"] = args.mode

    if args.settle_mode is not None:

        config["settle_mode"] = args.settle_mode

    config["diagnostic_id"] = {None: 0, "compile": 1, "zero": 2}[args.diagnostic]
    config["run_token"] = secrets.randbelow(2000000000) + 1
    validate_config(config)
    script = generate_script(config)

    diagnostic_mode = (
        config["diagnostic_id"] != 0
    )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    folder = (
        ROOT / "results"
        / f"{config['mode']}_{stamp}"
    )

    folder.mkdir(parents=True, exist_ok=True)

    (folder / "executed.script").write_text(script)

    with open(folder / "config.json", "w") as f:

        json.dump(config, f, indent=4)

    print("\nEXPERIMENT CONFIGURATION")
    print(json.dumps(config, indent=4))

    print(
        f"\nHost timeout: "
        f"{calculate_host_timeout(config):.1f} s"
    )

    # --------------------------------------
    # GENERATION ONLY
    # --------------------------------------

    if not args.execute:

        print("\nScript generated without robot motion.")

        if diagnostic_mode:
            print("[INFO] Diagnostic return detected.")

        print(f"Saved to: {folder}")

        return

    # --------------------------------------
    # BLOCK DIAGNOSTIC SCRIPT
    # --------------------------------------

    if diagnostic_mode:

        raise RuntimeError(
            "Diagnostic return is still present in "
            "spiral_search.script. "
            "Use test_script.py for diagnostic execution."
        )

    # --------------------------------------
    # PRE-EXECUTION CONFIRMATION
    # --------------------------------------

    print("\nPRE-EXECUTION CHECKS")

    print("1. TCP and payload configured correctly.")
    print("2. Peg aligned vertically.")
    print("3. Tool is free of contact.")
    print("4. Robot is stationary.")
    print("5. Surface is within configured approach travel.")
    print("6. No other robot program is running.")
    print("7. Workspace is clear.")
    print("8. Physical stop controls are accessible.")
    print("9. Process limits have been reviewed.")

    confirmation = input(
        "\nType EXECUTE to start: "
    )

    if confirmation != "EXECUTE":

        print("Experiment cancelled.")
        return

    rtde = None

    rows = []

    sent = False
    completed = False
    started = False

    final_state = None
    final_fault = None
    hole_found = None

    outcome = "NOT_STARTED"
    error_message = None

    try:

        # ----------------------------------
        # CONNECT RTDE
        # ----------------------------------

        rtde = rtde_receive.RTDEReceiveInterface(
            config["robot_ip"],
            config["rtde_frequency"],
            [],
            False,
            True
        )

        print("\nRTDE connected")

        robot_mode = rtde.getRobotMode()
        safety_mode = rtde.getSafetyMode()
        runtime_state = rtde.getRuntimeState()

        print(f"Robot mode: {robot_mode}")
        print(f"Safety mode: {safety_mode}")
        print(f"Runtime state: {runtime_state}")

        if robot_mode != 7:

            raise RuntimeError(
                "Robot is not in running mode"
            )

        if safety_mode != 1:

            raise RuntimeError(
                "Robot safety mode is not NORMAL"
            )

        if runtime_state != 1:

            raise RuntimeError(
                "Another robot program may be running"
            )

        initial_state = rtde.getOutputIntRegister(36)

        print(f"Initial register state: {initial_state}")

        # ----------------------------------
        # PRE-EXPERIMENT BASELINE
        # ----------------------------------

        print("\nRecording pre-experiment baseline...")

        record_duration(
            rtde,
            rows,
            duration=2.0,
            phase="baseline"
        )

        validate_baseline(rows, config)

        last_timestamp = rows[-1]["timestamp"]

        # ----------------------------------
        # SEND SCRIPT
        # ----------------------------------

        print("\nSending URScript...")

        # Mark transmission attempted before sending.
        sent = True

        send_script(
            config["robot_ip"],
            config["script_port"],
            script
        )

        outcome = "SCRIPT_SENT"

        host_start = time.monotonic()

        host_timeout = calculate_host_timeout(config)

        last_fresh = host_start
        last_print = 0.0
        last_state = initial_state

        # ----------------------------------
        # MONITOR EXPERIMENT
        # ----------------------------------

        while True:

            now = time.monotonic()

            if now - host_start > host_timeout:

                raise TimeoutError(
                    "Host experiment timeout exceeded"
                )

            if not started and now - host_start > 10.0:

                raise TimeoutError(
                    "Controller did not acknowledge start"
                )

            if not rtde.isConnected():

                raise ConnectionError("RTDE disconnected")

            sample = acquire_sample(rtde)

            if sample["timestamp"] == last_timestamp:

                if now - last_fresh > 0.5:

                    raise TimeoutError(
                        "RTDE timestamp stopped updating"
                    )

                time.sleep(0.0005)
                continue

            last_timestamp = sample["timestamp"]
            last_fresh = now

            sample["recording_phase"] = "experiment"

            rows.append(sample)

            state = sample["state"]
            fault = sample["fault"]

            # ------------------------------
            # SAFETY STATUS
            # ------------------------------

            if sample["safety_mode"] != 1:

                raise RuntimeError(
                    f"Safety mode changed to "
                    f"{sample['safety_mode']}"
                )

            # ------------------------------
            # START ACKNOWLEDGEMENT
            # ------------------------------

            if not started:

                if (
                    sample["run_token"] == config["run_token"]
                    and state in (1, 2, 3, 4, 5, 6, 7, 8, 9, 99)
                ):

                    started = True
                    outcome = "RUNNING"

                    print(
                        "\n[ACK] Controller execution confirmed"
                    )

            # ------------------------------
            # STATE TRANSITIONS
            # ------------------------------

            if state != last_state:

                print(
                    f"\n[STATE] "
                    f"{STATES.get(state, state)}"
                )

                last_state = state

            # ------------------------------
            # LIVE MONITORING
            # ------------------------------

            if now - last_print >= 0.5:

                print(
                    f"t={now-host_start:7.2f} s | "
                    f"Fx={sample['fx_n']:7.3f} N | "
                    f"Fy={sample['fy_n']:7.3f} N | "
                    f"Fz={sample['fz_n']:7.3f} N | "
                    f"R={sample['spiral_radius_mm']:5.2f} mm | "
                    f"Fz_win={sample['settle_mean_fz_n']:5.2f}"
                    f"\u00b1{sample['settle_std_fz_n']:4.2f} | "
                    f"State={state:3d} | "
                    f"Fault={fault}"
                )

                last_print = now

            # ------------------------------
            # INDEPENDENT HOST MONITORING
            # ------------------------------

            if sent and state not in (7, 99):

                if (
                    abs(sample["fx_n"]) > config["max_force_x"]
                    or abs(sample["fy_n"]) > config["max_force_y"]
                    or abs(sample["fz_n"]) > config["max_force_z"]
                    or sample["force_norm_n"] > config["max_total_force"]
                ):

                    raise RuntimeError(
                        "Host force limit exceeded"
                    )

                if (
                    abs(sample["tx_nm"]) > config["max_torque_x"]
                    or abs(sample["ty_nm"]) > config["max_torque_y"]
                    or abs(sample["tz_nm"]) > config["max_torque_z"]
                ):

                    raise RuntimeError(
                        "Host torque limit exceeded"
                    )

            # ------------------------------
            # EXPERIMENT TERMINATION
            # ------------------------------

            if started and state in (7, 99):

                final_state = state
                final_fault = fault
                hole_found = bool(sample["hole_found"])

                completed = True

                outcome = (
                    "COMPLETED" if state == 7
                    else "CONTROLLER_ABORT"
                )

                print("\nCONTROLLER RESULT")
                print("-" * 50)

                print(f"Final state: {STATES[state]}")
                print(f"Fault code: {fault}")

                print(
                    f"Fault description: "
                    f"{FAULTS.get(fault, 'Unknown fault')}"
                )

                if config["mode"] == "hole_search":
                    print(f"Hole found: {hole_found}")

                break

            if (
                started
                and sample["runtime_state"] == 1
                and state not in (7, 99)
            ):

                raise RuntimeError(
                    "Controller program stopped unexpectedly"
                )

            time.sleep(0.0005)

        # ----------------------------------
        # POST-EXPERIMENT MONITORING
        # ----------------------------------

        print("\nRecording post-experiment data...")

        record_duration(
            rtde,
            rows,
            duration=2.0,
            phase="post_experiment"
        )

    except KeyboardInterrupt:

        outcome = "USER_INTERRUPTED"
        error_message = "KeyboardInterrupt"

        print("\nExperiment interrupted by user.")

    except Exception as exc:

        outcome = "ERROR"
        error_message = str(exc)

        print(f"\nExperiment error: {exc}")

    finally:

        # ----------------------------------
        # STOP REQUEST IF NECESSARY
        # ----------------------------------

        if sent and not completed:

            request_stop(config)

            if rtde is not None and rtde.isConnected():

                try:

                    record_duration(
                        rtde,
                        rows,
                        duration=2.0,
                        phase="post_abort"
                    )

                except Exception as exc:

                    print(
                        f"Post-abort recording failed: {exc}"
                    )

        # ----------------------------------
        # SAVE DATA
        # ----------------------------------

        save_results(rows, folder)

        summary = {

            "mode": config["mode"],
            "settle_mode": config["settle_mode"],
            "outcome": outcome,
            "controller_acknowledged": started,
            "controller_terminal_state_received": completed,
            "final_state": final_state,
            "final_fault": final_fault,
            "hole_found": hole_found,
            "error": error_message,
            "samples": len(rows),
        }

        with open(folder / "run_summary.json", "w") as f:

            json.dump(summary, f, indent=4)

        if rtde is not None:

            rtde.disconnect()

        print(f"\nOutcome: {outcome}")


if __name__ == "__main__":

    main()
