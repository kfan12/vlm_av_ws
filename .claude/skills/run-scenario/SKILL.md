---
name: run-scenario
description: "This skill should be used when the user asks to \"run the inlane row\", \"run an AEB scenario\", \"run the lidar dropout test\", \"run the ACC follow scenario\", \"run the pass_1_0 overtake row\", \"rerun row X\", \"run the matrix\", or wants one recorded AEB, ACC or overtake scenario executed end to end and judged against the published reference row. Args: aeb|acc|overtake ROW [SPEED] [depth|lidar]. Last verified against the code 2026-11-30."
---

# Run one scenario and judge it

One scenario is one command, a health gate, a recording, an analysis and a verdict against a reference row.
Run it through the `wsl-ros-ops` rules (script file, background, log file).

## 1. Resolve the arguments

| Kind | Rows | Speed | Sensor | World | GL |
| --- | --- | --- | --- | --- | --- |
| aeb | `inlane outlane outlane_left partial curve sudden mpc_timeout sensor_dropout` | required (1.0, 2.0, 3.0 in the matrices) | `AEB_SENSOR=depth` (default) or `lidar`; `sensor_dropout` is lidar only | `urban_course` (fixed by the script) | software |
| acc | `follow lead_brake stop_go curve cut_in` | set speed, default 3.0 | lidar (fixed) | `urban_course` (fixed) | software |
| overtake | `pass_1_0 pass_1_5 too_fast left_blocked speeds_up early_speedup truck_stops` | set speed, default 3.0 | lidar (fixed) | `urban_straight` (script default, `WORLD=` overrides) | software |

Unknown row or an aeb row with no speed: stop and ask.

## 2. Check for leftovers, then run

```bash
cd ~/vlm_av_ws
bash scripts/stop_av_stack.sh -n          # lists leftovers without stopping them
[AEB_SENSOR=lidar] ./scripts/run_aeb_scenario.sh ROW SPEED   > ~/scenario_work/ROW.log 2>&1
./scripts/run_acc_scenario.sh ROW [SPEED]                     > ~/scenario_work/ROW.log 2>&1
./scripts/run_overtake_scenario.sh ROW [SPEED]                > ~/scenario_work/ROW.log 2>&1
```

A run takes 2-4 minutes (stack up to 120 s, recording 40-90 s, analysis); overtake rows record 80-140 s.

## 3. Validate the run before reading numbers

In the log, in this order:

1. `stack never came up healthy` or `arbiter never handed over`: look at `log/<runner>/<label>/stack.log` (GL context failure, frozen sim, a crashed node) and rerun once; report if it repeats.
2. Any `INVALID RUN:` line voids the session (no odometry, no AEB status, no lead odometry, no ACC state, no overtake status, dead lead driver); say which and why, do not analyze.
3. The `rows:` counts: `aeb_status` about 20 per second of recording, `odom_truth` about 40 per second; far fewer means a stall.
4. The `control source` lines: `none -> fault_aeb_status -> (stop_no_fresh_source ->) mpc` at start is normal.

## 4. Compare with the reference row

- aeb, depth: `docs/reports/aeb_scenario_matrix.md` (2026-10-25) and the same-day depth rows in `docs/reports/lidar_aeb_matrix.md` (2026-11-08, preferred: same environment).
- aeb, lidar: `docs/reports/lidar_aeb_matrix.md`; `sensor_dropout` has its own table there (fault within 0.7 s, standstill within 1.5 s, never moves again).
- acc: `docs/reports/lidar_acc.md` (the Accept table it reproduces is in `local/plans/lidar/l5_lidar_acc_coordinator.md`); `analyze_acc_run.py` prints every metric that table names.
- overtake: the Accept table of `local/plans/overtake/o1_truck_overtake.md` and the reference batch in `local/notes/lidar_implementation.md` section 6.10 (check `docs/reports/` for an overtake report first: when one is there it is the reference); `python3 tools/avkit/analyze_overtake_run.py <session> --plots` writes `overtake_metrics.json` and `overtake.png`, and the runner also writes `acc_metrics.json`.

Metrics to put side by side: `source_sequence`, `first_braking.gt_standoff_m` (first seen), `standstill_gt_standoff_m` (stop gap), `command_gate_response_sec`, `time_to_standstill_s`, `contact`, `false_positive_brakes`; for ACC `min_gap_m`, `contact`, `aeb_intervened`, `steady_gap_error_m`, `steady_time_gap_s`, `acc_gap_error_m`, `cap_drop_latency_s`, `restart_lag_s`, `max_over_set_speed_mps`, `binding_counts`; for overtake `started`, `completed`, `aborted`, `contact`, `min_lateral_clearance_m`, `merge_gap_m`, `aeb_braking_ticks`, `left_lane_outside_manoeuvre_sec`, `hold_after_start_ticks`, `truck_rear_error_seen_m`.
Tolerances: stop gaps within about 0.2 m of the reference row (the measured depth-lidar spread), first seen within 1 m, 0 false positives, no contact; one run outside that is a reason to rerun, two are a finding.
Overtake rows are judged by the Accept table's thresholds (clearance >= 0.7 m, merge gap >= 5 m, seen rear error <= 1.0 m, any AEB braking is a failure), not by closeness to the reference batch.
Look at `timeline.png` / `acc.png` / `overtake.png` before writing the verdict.

## 5. Report

Three lines minimum: the session name and log path; pass/fail per metric with both numbers; what was invalid or unusual.
If the run changed a published result, say that the report needs updating (`write-test-report`), do not edit the report silently.

## How to check this skill is still right

```bash
bash .claude/skills/run-scenario/check.sh
```
