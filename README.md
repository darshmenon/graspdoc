# graspdoc

[![License](https://img.shields.io/badge/license-Apache--2.0-green)](LICENSE) ![python](https://img.shields.io/badge/python-3.9%2B-blue)

**Use it when** a pick-and-place trial reports success but you doubt it, or fails and you want to know how.

**What it does:** reads one trial record (true object poses, gripper gap, MTC result, planning-scene pose) and names the failure:
`FALSE_SUCCESS`, `EMPTY_GRASP`, `NEVER_LIFTED`, `DROPPED_IN_TRANSIT`, `TIP_AFTER_PLACE`, `MISSED_TARGET`, `SCENE_MISMATCH`,
`COLLISION_APPROACH`, each with a hint. Read-only, no ROS, no simulator. Judges by true object pose (rules in `graspdoc/judge.py`, the same as the
`shared_judge` place judge), never by what the controller logged. No dependencies beyond Python 3.

```
python3 -m graspdoc trials.json     # exit 1 if any ERROR
python3 -m pytest -q tests
```

If a benchmark CSV did not measure lift or position, add `--unknown-missing` to `--csv`: empty, `nan` or absent `lifted_m`
and error values are then reported as "not judged" instead of read as zero, and those trials are not counted as clean.

Record fields are listed at the top of `graspdoc/core.py`; a working example is `tests/example_trial.json`.
Extra flags: `--validate` (check fields only), `--summary` (per-code counts with Wilson intervals), `--sweep-tol 0.02 0.05 0.08` (clean count at each place tolerance).

Rough mapping to public failure vocabularies (names differ, meanings overlap): `EMPTY_GRASP` is a missed or incomplete grasp, `SLIP_DURING_LIFT` and `DROPPED_IN_TRANSIT` are slip or drop, `MISSED_TARGET` and `TIP_AFTER_PLACE` are placement errors, `COLLISION_APPROACH` is a planning or collision error.

**Limits:** tests use synthetic trials written by the author; thresholds (3 cm lift, 2 cm scene, 30 deg tilt) are starting values,
not derived from hardware; not yet run on real UR3 trial logs. Simulation only.

## Install

```bash
pip install git+https://github.com/darshmenon/graspdoc
graspdoc --help
```

## Tested on

- 2026-12-18: `python3 -m graspdoc --csv --quiet` on `UR3_ROS2_PICK_AND_PLACE/testing/benchmark_50picks_jitter5cm.csv` (simulation data, saved file, no new run): 44 trials judged, 9 clean, 9 with `FALSE_SUCCESS`, 35 with `MISSED_TARGET`; no crash or wrong output seen. The other two CSVs mentioned below were tried earlier by the author and were not rerun on this date.
- Unit tests (`python3 -m pytest -q tests`): 10 pass, 2026-12-18.

## On the UR3 benchmark CSVs

`python3 -m graspdoc --csv --quiet ~/UR3_ROS2_PICK_AND_PLACE/testing/benchmark_50picks_jitter5cm.csv`

The CSVs have no start pose, so the pick point is assumed 0.20 m from the target (see `graspdoc/from_csv.py`). On the three files
tried (46, 44 and 3 executed trials) the verdict agrees with the CSV `success` column on every trial. That is a consistency
check, not new evidence. Here `FALSE_SUCCESS` means MTC reported success and the object ended 5 cm or more from the target
(2F-140 cylinder file: 17 of 46; the cylinder results are withdrawn as a Gazebo contact artefact, see the UR3 docs).
Finger gap and tilt are not in the CSVs, so `EMPTY_GRASP` and tilt-based `TIP_AFTER_PLACE` cannot fire from them.

## Works well with

| Repo | How |
|---|---|
| [armdoc](https://github.com/darshmenon/armdoc) | check the arm itself first |
| [UR3_ROS2_PICK_AND_PLACE](https://github.com/darshmenon/UR3_ROS2_PICK_AND_PLACE) | grasping stack to diagnose |
| [forcetrace](https://github.com/darshmenon/forcetrace) | force data for failed grasps |

More robotics tools and stacks: [github.com/darshmenon](https://github.com/darshmenon?tab=repositories). If this helps you, a star on the repos you use is appreciated.
