# UR5e Force/Torque Toolkit

Python and URScript tools for logging, viewing and analysing the UR5e's built-in
force/torque (F/T) sensor, controlling the Robotiq gripper, and running a guarded
contact-detection experiment.

Part of the BoxBot project (Saxion – Smart Mechatronics and Robotics Research Group).

---

## Contents

1. [Folder structure](#folder-structure)
2. [Setup](#setup)
3. [Robot preparation](#robot-preparation)
4. [Sensor tools](#sensor-tools)
   - [Live plot](#live-plot--live_ftpy)
   - [Logging](#logging--log_ftpy)
   - [Plotting and statistics](#plotting-and-statistics--plot_ftpy)
   - [Zeroing the sensor](#zeroing-the-sensor)
5. [Robotiq gripper](#robotiq-gripper)
6. [Experiment 01 – Contact detection](#experiment-01--contact-detection)
7. [Key results so far](#key-results-so-far)
8. [Safety notes](#safety-notes)

---

## Folder structure

```
ur5e_ft/
├── environment.yml          # Conda environment (ur5e_ft)
├── live_ft.py               # Real-time F/T plot (PyQt6 + pyqtgraph)
├── log_ft.py                # Log wrench, pose and speed to CSV
├── plot_ft.py               # Plots + statistics for a logged CSV
├── send_script.py           # Sends zero_sensor.script to the robot
├── zero_sensor.script       # URScript: zero_ftsensor()
├── test_gripper.py          # Sends Gripper.script to the robot
├── Gripper.script           # Robotiq driver functions + open/close test
├── gripper.script           # 10-cycle open/close test (needs the rq_* functions)
├── UR_Robotiq /             # Original Robotiq example files (folder name ends in a space)
├── data/                    # CSV logs from log_ft.py
├── plots/<log name>/        # Output of plot_ft.py
├── experiments/
│   └── 01_contact_detection/
└── presentation/            # Results deck + figure scripts
```

---

## Setup

### Software

```bash
conda env create -f environment.yml
conda activate ur5e_ft
```

Main packages: `ur_rtde 1.6.6`, `numpy`, `pandas`, `scipy`, `matplotlib`, `PyQt6`, `pyqtgraph` (Python 3.11).

### Network

| Item | Value |
|---|---|
| Robot IP | `192.168.2.7` |
| RTDE | port 30004 (via `ur_rtde`) |
| URScript (secondary interface) | port 30002 |

The PC must be on the same subnet (e.g. `192.168.2.x`). Check the connection with `ping 192.168.2.7`.

---

## Robot preparation

1. Power on the robot and release the brakes.
2. Set the **payload mass and centre of gravity** (gripper included) on the teach pendant. Wrong values give offsets in the F/T readings.
3. Set the robot to **Remote Control** if scripts are sent over port 30002.
4. Make sure no other program is running on the robot.

---

## Sensor tools

### Live plot – `live_ft.py`

Shows Fx, Fy, Fz, Tx, Ty, Tz in real time (a rolling window of the last 500 samples, refreshed every 20 ms).

```bash
python live_ft.py
```

Close the window to disconnect.

### Logging – `log_ft.py`

Records wrench, force/torque magnitudes, TCP pose and TCP speed to `data/<name>_<YYYYMMDD_HHMMSS>.csv`.

```bash
python log_ft.py --name T02_zeroing --duration 60 --rate 125
```

| Argument | Default | Meaning |
|---|---|---|
| `--ip` | `192.168.2.7` | Robot IP |
| `--rate` | `125` | Sampling rate [Hz] |
| `--duration` | `60` | Logging time [s] |
| `--name` | `static_test` | File name prefix |

CSV columns: `time, Fx, Fy, Fz, Tx, Ty, Tz, F_mag, T_mag, X, Y, Z, Rx, Ry, Rz, Vx, Vy, Vz, Wx, Wy, Wz`
(forces in N, torques in Nm, positions in m, rotations in rad).

Press `Ctrl+C` to stop early. The file is saved either way.

### Plotting and statistics – `plot_ft.py`

```bash
python plot_ft.py data/T02_zeroing_20261130_162859.csv --cutoff 5
```

Writes to `plots/<csv name>/`:

| Output | Description |
|---|---|
| `Fx.png … Tz.png`, `forces.png`, `torques.png` | Time signals |
| `force_magnitude.png`, `torque_magnitude.png` | Resultant force/torque |
| `histogram_*.png`, `boxplot_*.png` | Distributions |
| `filtered_*.png` | Raw vs 4th-order Butterworth low-pass (`--cutoff` Hz) |
| `spectrum_*.png` | Welch power spectral density |
| `drift_*.png` | 5 s rolling mean |
| `tcp_position.png`, `tcp_velocity.png`, `tcp_angular_velocity.png` | Robot motion |
| `sampling_interval.png` | RTDE timing check |
| `statistics.csv` | Mean, std, RMS, min, max, peak-to-peak, drift per channel |

### Zeroing the sensor

```bash
python send_script.py        # sends zero_sensor.script → zero_ftsensor()
```

Zero only when the robot is **stationary, not touching anything, and carrying its final payload**.

### Recorded sensor tests

| Log | Condition |
|---|---|
| `T01_static_20261130_161114` | Static, not zeroed, manual pushes on the tool |
| `T02_zeroing_20261130_162859` | Static, after zeroing |
| `T03_gripper_20261201_110145` | Gripper mounted |
| `gripper_open_close_20261201_160148` | Gripper mounted, zeroed at ~44 s |
| `gripper_open_close_20261201_160336` | Gripper open/close cycles after zeroing |

---

## Robotiq gripper

The gripper is driven by URScript sent to port 30002. The script talks to the
Robotiq URCap on the controller (`127.0.0.1:63352`), so **the Robotiq URCap must be installed and active**.

```bash
python test_gripper.py       # asks for confirmation, then sends Gripper.script
```

`Gripper.script` contains the full set of Robotiq functions (`rq_activate_and_wait`,
`rq_open_and_wait`, `rq_close_and_wait`, `rq_move_and_wait`, `rq_set_speed_norm`, `rq_set_force_norm`, …).
At the end it runs a short test: activate → speed/force 20 % → open → close → open.

`gripper.script` (lower-case) is a 10-cycle open/close test that also zeroes the F/T sensor.
It calls the `rq_*` functions but does not define them, so it **cannot run on its own**.
Paste its loop into the end of `Gripper.script` to use it.

> Gripper motion causes short F/T spikes (up to ~7 N on Fy).
> Do not run contact detection while the gripper is moving, and zero the sensor after grasping.

---

## Experiment 01 – Contact detection

`experiments/01_contact_detection/`

The robot moves slowly along an approach direction (default −Z) and stops as soon as the
contact force along that direction reaches a threshold. The stop logic runs **on the
controller** (URScript), while Python logs RTDE data at 500 Hz.

### Files

| File | Purpose |
|---|---|
| `config.json` | All parameters |
| `run_experiment.py` | Runs a mode, validates, sends the script, logs telemetry |
| `scripts/contact_detection.script` | URScript template (`@PARAM@` placeholders filled from config) |
| `scripts/zero_sensor.script` | Zeroing with handshake on output register 36 |
| `analyse_results.py` | Metrics + plots for a result folder |
| `check_speed_scaling.py` | Prints speed scaling, robot/safety mode (run if the robot moves slower than expected) |

### Main parameters (`config.json`)

| Key | Value | Meaning |
|---|---|---|
| `approach_direction` | `[0, 0, -1]` | Direction in the base frame (normalised) |
| `approach_velocity_m_s` | `0.00025` | Approach speed (0.25 mm/s) |
| `contact_threshold_n` | `5.0` | Stop when force along the direction ≥ this value |
| `max_displacement_m` | `0.100` | Travel limit |
| `timeout_s` | `120` | Time limit |
| `abort_force_n` / `abort_lateral_force_n` / `abort_torque_nm` | `15` / `8` / `1.0` | Abort limits |
| `baseline_duration_s` | `5.0` | Baseline recording after zeroing |
| `max_baseline_mean_n` / `max_baseline_std_n` | `1.0` / `0.5` | Baseline acceptance |
| `dry_run_displacement_m` | `0.001` | Travel in dry-run mode (1 mm) |
| `rtde_frequency` | `500` | Logging rate [Hz] |

### Workflow

Run the modes in this order:

```bash
cd experiments/01_contact_detection

python run_experiment.py --mode inspect               # print pose, wrench, safety bits – no motion
python run_experiment.py --mode baseline              # zero + 5 s baseline check – no motion
python run_experiment.py --mode dry-run  --trial 1    # 1 mm motion, no contact expected
python run_experiment.py --mode contact  --trial 1    # full guarded approach
```

Each run:
1. Checks the robot is stationary and the safety status is normal.
2. Asks you to type `ZERO`, then zeroes the sensor and records a 5 s baseline.
3. Validates the baseline (bias, noise, threshold margin, stationary, torque).
4. For motion modes, asks you to type `APPROACH`, then sends the script and logs until the end.

### Stop and status codes (output integer register 36)

| Code | Meaning |
|---|---|
| 10 / 11 | Zeroing / zeroed |
| 20 | Approaching |
| 21 | Contact threshold reached |
| 22 / 23 | Travel limit / timeout |
| 24 / 25 / 26 | Force / torque / lateral-force abort |
| **30** | Finished – contact detected |
| **31** | Finished – no contact (limit reached) |
| **32** | Finished – aborted |

Abort checks run before the contact check in every control cycle.

### Output

Each run creates `results/<mode>_<trial>_<timestamp>/`:

| File | Content |
|---|---|
| `config.json` | Copy of the config used |
| `baseline.csv` | Baseline data |
| `executed.script` | The exact URScript sent |
| `telemetry.csv` | Pose, speed, wrench, contact force, displacement, status (500 Hz) |

> `telemetry.csv` and `baseline.csv` are large and are **not included in this repository**
> (see `.gitignore`). The committed result folders keep the config, executed script,
> `metrics.csv`, baseline statistics and plots.

### Analysis

```bash
python analyse_results.py --folder results/contact_004_20261202_135207_098024
python analyse_results.py --all
```

Adds `metrics.csv`, `baseline_statistics.csv` and the plots
`01_forces` … `07_wrench_magnitude`, `baseline_forces`, `baseline_torques`.

`metrics.csv` includes: detection displacement, force at detection, peak force,
overshoot, stopping distance, stop position, RTDE rate and maximum sample gap.

---

## Key results so far

**Sensor (after zeroing, static):**
- Noise σ 0.10–0.16 N (forces), < 0.005 Nm (torques)
- Drift ≤ 0.12 N over 60 s
- Offset up to 4.7 N if not zeroed

**Contact detection (5 N threshold):**

| Speed [mm/s] | Peak force [N] | Overshoot [N] |
|---|---|---|
| 0.10 | 6.84 | 1.84 |
| 0.25 | 7.33 – 8.26 | 2.33 – 3.26 |
| 0.50 | 11.40 | 6.40 |
| 1.00 | 14.94 | 9.94 |

- Detection force 5.03–5.17 N; robot stops within 0.02 mm.
- Surface height repeatable within 0.03 mm.
- Recommended: approach at ≤ 0.25 mm/s, start a few mm above the surface.

---

## Safety notes

- Keep a hand on the emergency stop during every motion test.
- Always do a **dry run** after changing direction, speed or start pose.
- Start the contact test within the travel limit of the surface (trials 001/002 started too high and stopped on the travel limit, as designed).
- Only set `verified_3pe_status_bit: true` after checking the firmware and 3-position enabling device behaviour.
- If the final status is not 30, 31 or 32, inspect the robot before sending any further command.
