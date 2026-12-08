# Experiment 02 – Force-Controlled Spiral Search

The robot approaches a surface, settles to a constant downward force, holds it, and
then moves in an outward **Archimedean spiral** while keeping that force. In
`hole_search` mode it stops when the peg drops into a hole.

All motion and safety logic runs **on the controller** as one URScript state
machine (`spiral_search.script`). Python generates the script from
`config.json`, sends it, logs RTDE data at 500 Hz and supervises with its own
host-side force/torque limits.

This is phase 2 (search) of the insertion pipeline. It builds on
[Experiment 01 – Contact detection](../01_contact_detection).

---

## Files

| File | Purpose |
|---|---|
| `config.json` | All parameters (mode, forces, speeds, spiral, limits) |
| `spiral_search.script` | URScript template; `{{parameter}}` placeholders are filled from the config |
| `run_experiment.py` | Validates the config, generates the script, runs the experiment, logs data |
| `test_communication.py` | Sends a tiny script that steps register 36 through 101 → 102 → 103 (no motion) |
| `test_script.py` | Sends a non-motion diagnostic build of the full script (`compile` or `zero`) |
| `analyse_results.py` | Plots for one result folder |
| `*.bak`, `*.pre_regulated` | Backups of earlier versions (not used) |

---

## Modes

Set `"mode"` in `config.json` or pass `--mode`:

| Mode | What happens | Normal end |
|---|---|---|
| `force_hold` | Approach → settle → hold the target force for `force_hold_duration` | Completed after the hold |
| `flat_spiral` | As above, then spiral out to `spiral_max_radius` (no hole expected) | Completed at full radius |
| `hole_search` | As above, stops when a hole is confirmed | Hole found, or fault 24 at full radius |

## Settle modes

How the force is brought to the target before the hold. Set `"settle_mode"` or pass `--settle-mode`:

| Settle mode | Z control | Settle criterion |
|---|---|---|
| `average` | UR `force_mode` (Z compliant) | `settle_consecutive_windows` windows of `settle_window` s with mean within `force_tolerance` and std ≤ `settle_max_std` |
| `timed_force` | UR `force_mode` | Fixed wait `settle_bypass_wait`, then window mean within `settle_bypass_tolerance` |
| `timed_position` | Position control (no force mode) | Same timed check; force mode is switched on only at a hole candidate |
| `regulated_position` | Position control + own force loop (no UR force mode) | Same window check as `average` |

**Own force loop (`regulated_position`)**, executed every control cycle:

```
Fz_filt += α · (Fz − Fz_filt)          α = dt / (regulation_filter_time + dt)
vz       = regulation_gain · (Fz_filt − target_force)
|vz|    ≤ regulation_max_speed
```

The spiral XY velocity is added on top of `vz` with `speedl`.

---

## State machine

```
INITIALISING → zero checks → APPROACH → FORCE_SETTLING → FORCE_CONTROL (hold)
      → SPIRAL_SEARCH ⇄ HOLE_ENTRY_CANDIDATE → HOLE_ENTRY → COMPLETED
                                         any fault → ABORTED
```

1. **Pre-zero check:** the wrench and speed must be quiet (`baseline_force_limit`, `baseline_torque_limit`).
2. **Zero** with `zero_ftsensor()`, then check for 100 cycles (`post_zero_force_limit`, `post_zero_torque_limit`).
3. **Approach** with `speedl` along −Z at `approach_velocity` until Fz ≥ `contact_threshold`.
4. **Settle** to `target_force` (see settle modes). The first window is ignored because it carries the approach preload.
5. **Hold** for `force_hold_duration`. Aborts if a window std exceeds `hold_max_std`.
6. **Spiral:** r = (p / 2π)·θ with pitch `spiral_pitch`, constant tangential speed `spiral_velocity`, up to `spiral_max_radius`.
7. **Hole onset** (`hole_search` only): the TCP drops ≥ `hole_onset_depth` below the spiral plane **or** Fz falls ≥ `hole_force_drop` below target, for `hole_onset_duration`. Lateral motion stops.
8. **Hole confirm:** depth ≥ `hole_entry_depth` for `hole_entry_duration` within `hole_confirm_timeout`. Otherwise the onset is treated as false and the spiral resumes.

### State codes (output integer register 36)

| Code | State | Code | State |
|---|---|---|---|
| 1 | INITIALISING | 6 | HOLE_ENTRY |
| 2 | APPROACH | 7 | COMPLETED |
| 3 | CONTACT | 8 | FORCE_SETTLING |
| 4 | FORCE_CONTROL (hold) | 9 | HOLE_ENTRY_CANDIDATE |
| 5 | SPIRAL_SEARCH | 99 | ABORTED |
| 101–103 | Communication test | 104 / 105 | Compile / zero diagnostic complete |

### Fault codes (output integer register 37)

| Code | Meaning |
|---|---|
| 10 / 11 / 12 | Individual force / resultant force / torque limit exceeded |
| 13 / 14 | Axial / lateral displacement limit exceeded |
| 20 | Surface not reached within `approach_max_distance` (start closer) |
| 21 | Approach timeout |
| 22 | Force did not settle within `force_settle_timeout` |
| 23 | Spiral search timeout |
| 24 | Hole not found (full radius reached in `hole_search`) |
| 25 / 26 | Pre-zero / post-zero baseline rejected |
| 27 | Timed settle: mean force outside the band after the wait |
| 28 | Force oscillation during hold (window std too high) |

### Other registers

| Register | Content |
|---|---|
| int 38 | Spiral radius [µm] |
| int 39 | Run token (random per run; ties RTDE data to the script that was sent) |
| int 40 | Hole found (1) |
| int 41 / 42 | Last settle window mean / std of Fz [mN] |

---

## Main parameters (`config.json`)

| Group | Key | Current value | Meaning |
|---|---|---|---|
| Approach | `approach_velocity` | 0.00025 m/s | 0.25 mm/s guarded approach |
| | `approach_max_distance` | 0.01 m | Fault 20 if no contact within 10 mm |
| | `contact_threshold` | 3.0 N | Contact detected |
| Force | `target_force` | 5.0 N | Normal force during hold and spiral |
| | `force_tolerance` | 2.0 N | Settle band (±) |
| | `force_hold_duration` | 5.0 s | Hold time |
| | `force_settle_timeout` | 8.0 s | Fault 22 after this |
| Settle | `settle_mode` | `average` | See settle modes |
| | `settle_window` / `settle_max_std` | 0.5 s / 1.0 N | Window check |
| | `settle_consecutive_windows` | 3 | Good windows in a row |
| | `hold_max_std` | 1.5 N | Fault 28 above this |
| Regulation | `regulation_gain` | 2e-5 (m/s)/N | Own force loop gain |
| | `regulation_max_speed` | 0.0003 m/s | Speed cap |
| | `regulation_filter_time` | 0.02 s | Low-pass time constant |
| Spiral | `spiral_pitch` | 0.0005 m | Distance between turns |
| | `spiral_max_radius` | 0.003 m | Search radius |
| | `spiral_velocity` | 0.0005 m/s | Tangential speed |
| | `spiral_timeout` | 180 s | Fault 23 after this |
| Hole | `hole_onset_depth` / `hole_force_drop` | 0.2 mm / 2.5 N | Onset criteria |
| | `hole_entry_depth` / `hole_entry_duration` | 0.5 mm / 0.1 s | Confirmation |
| | `hole_confirm_timeout` | 2.5 s | Resume spiral after this |
| Limits | `max_force_x/y/z`, `max_total_force` | 8 / 8 / 12 / 15 N | Force limits (script + host) |
| | `max_torque_x/y/z` | 0.8 Nm | Torque limits (script + host) |
| | `max_axial_displacement` | 1.5 mm | Fault 13 |
| | `max_axial_velocity` | 0.3 mm/s | Z speed limit in force mode |
| UR force mode | `force_mode_damping` | 0.9 | `force_mode_set_damping` |
| | `force_mode_gain_scaling` | 0.25 | `force_mode_set_gain_scaling` (`null` to skip; not on every PolyScope version) |

`run_experiment.py` validates the config before anything is sent, for example the
parameter ranges, that the settle windows fit in the timeout, and that
`hole_confirm_timeout` leaves enough time to sink `hole_entry_depth`.

---

## Workflow

```bash
cd experiments/02_spiral_search

# 1. Communication check – no motion
python test_communication.py

# 2. Script diagnostics – no motion
python test_script.py --mode compile     # full script compiles and starts (state 104)
python test_script.py --mode zero        # zero checks pass (state 105)

# 3. Generate only – writes the script and config to results/, no robot command
python run_experiment.py --mode force_hold --settle-mode regulated_position

# 4. Execute
python run_experiment.py --mode force_hold  --settle-mode regulated_position --execute
python run_experiment.py --mode flat_spiral --settle-mode regulated_position --execute
python run_experiment.py --mode hole_search --settle-mode regulated_position --execute
```

| Argument | Meaning |
|---|---|
| `--mode` | `force_hold`, `flat_spiral` or `hole_search` (overrides config) |
| `--settle-mode` | `average`, `timed_force`, `timed_position`, `regulated_position` (overrides config) |
| `--execute` | Actually run on the robot. Without it, the script is only generated |
| `--diagnostic` | `compile` / `zero`: generate a diagnostic build (send it with `test_script.py`) |

With `--execute` the program:
1. Prints a pre-execution checklist and asks you to type `EXECUTE`.
2. Connects RTDE and checks robot mode, safety mode and runtime state.
3. Records a short **baseline** and rejects the run if the force or torque is too high.
4. Sends the script and waits for the controller to acknowledge the **run token**.
5. Logs at 500 Hz, prints state, Fz and radius, and enforces host-side force/torque limits.
6. Records a few seconds after the end (`post_experiment`), then saves everything.

`Ctrl+C` or a host-side limit sends a software stop (`end_force_mode()` + `stopl`).
Always confirm the robot has actually stopped.

---

## Output

Each run creates `results/<mode>_<YYYYMMDD_HHMMSS_ffffff>/`:

| File | Content |
|---|---|
| `config.json` | Full config used, including defaults, run token and diagnostic id |
| `executed.script` | The exact URScript sent |
| `data.csv` | RTDE log: wrench, pose, speed, state, fault, radius, hole flag, settle mean/std, robot/safety mode, `recording_phase` (`baseline`, `experiment`, `post_experiment`, `post_abort`), `time_s` |
| `run_summary.json` | Outcome (`COMPLETED`, `CONTROLLER_ABORT`, `USER_INTERRUPTED`, `ERROR`), final state, final fault, hole found, error message, sample count |

### Analysis

```bash
python analyse_results.py --folder results/<run folder>
python analyse_results.py --folder results/<run folder> --show   # also open the figures
```

Writes `plots/` inside the run folder:

| Plot | Content |
|---|---|
| `01_force_components` / `02_torque_components` | Fx, Fy, Fz / Tx, Ty, Tz with state transitions |
| `03_force_regulation` | Fz vs target and band |
| `04_spiral_trajectory` | XY path of the TCP |
| `05_tcp_displacement` / `06_tcp_velocity` | TCP motion |
| `07_resultant_loads` | Force and torque magnitude |
| `08_experiment_states` | State over time |
| `09_spiral_radius` | Commanded spiral radius |

---

## Safety notes

- Start within `approach_max_distance` (10 mm) of the surface, otherwise the run ends with fault 20.
- Set the correct payload and TCP. The tool must be free of contact before zeroing.
- Run `test_communication.py` and `test_script.py` after any change to the script.
- Run `force_hold` first, then `flat_spiral`, and only then `hole_search`.
- Keep a hand on the emergency stop. The software stop is a convenience, not a safety function.
