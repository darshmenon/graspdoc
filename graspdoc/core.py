"""ROS-free diagnosis of one pick-and-place trial from true poses. Read-only: it never trusts what MTC reported. Judging rules live in judge.py.

A trial is a dict (JSON-able):
  reported_success  bool   what the pipeline (MTC action result) said
  mtc_error         str    MTC / MoveIt error text or code, "" if none
  start, end        [x,y,z] true object pose before and after the trial (from the simulator, not the planning scene)
  target_xy         [x,y]  place target;  tol  place tolerance in m
  object_z          [[t,z],...] true object height over time (optional)
  release_t         float  time the gripper opened (optional)
  finger_gap        [[t,gap],...] gripper opening in m (optional);  closed_gap  gap when closed on nothing
  scene_pose        [x,y,z] object pose in the MoveIt planning scene at pick time (optional)
  tilt_deg          float  object tilt from upright at the end (optional)
  unknown           list   what was not measured: "lift", "xy", "z" (optional); judgments needing it are skipped,
                           and the matching numbers in the record are placeholders
"""
import math
from dataclasses import dataclass

from .judge import judge_place

ERROR, WARN = "ERROR", "WARN"
LIFT_MIN, SCENE_TOL, TILT_MAX_DEG, DROP_MIN, SLIP_MIN = 0.03, 0.02, 30.0, 0.03, 0.01   # starting values, not from hardware

HINTS = {
    "FALSE_SUCCESS": "Pipeline said success but the object did not end where it should. Judge by true pose, not the action result.",
    "EMPTY_GRASP": "Fingers closed fully and the object never rose: grasp missed it. Check object pose error, TCP offset, grasp width.",
    "NEVER_LIFTED": "Object moved or stayed without being carried. Check finger contact and friction, and lift distance.",
    "DROPPED_IN_TRANSIT": "Object rose, then fell before release. Check grip force, grasp height on the object, transit speed.",
    "SLIP_DURING_LIFT": "Object sagged a little before release (more than 1 cm, less than a full drop): the grip is marginal. Raise grip force or friction, slow the lift.",
    "TIP_AFTER_PLACE": "Object ended tilted or not at rest height: toppled on release. Check release height and place pose.",
    "MISSED_TARGET": "Object rested outside the place tolerance. Check place pose and object slip in the gripper.",
    "SCENE_MISMATCH": "Planning-scene object pose differs from true pose: perception or scene update is off, plans use a wrong object.",
    "COLLISION_APPROACH": "MTC reported a collision or no valid approach. Check collision padding, object size in the scene, approach direction.",
    "NO_POSE": "No true object pose available: nothing can be judged. Record the object pose from the simulator.",
}


@dataclass
class Finding:
    level: str
    code: str
    msg: str

    def __str__(self):
        return f"{self.level:5} [{self.code}] {self.msg}  -> {HINTS[self.code]}"


def _xy(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


NOT_JUDGED = {"lift": "lift, empty grasp, drop", "xy": "target miss", "z": "end height"}


def not_judged(t):
    """What could not be judged in this trial, in words ("" when everything was measured)."""
    return "; ".join(v for k, v in NOT_JUDGED.items() if k in (t.get("unknown") or ()))


def diagnose(t):
    out = []
    add = lambda lvl, code, msg: out.append(Finding(lvl, code, msg))
    start, end = t.get("start"), t.get("end")
    if start is None or end is None:
        return [Finding(ERROR, "NO_POSE", "start or end object pose missing")]
    err = (t.get("mtc_error") or "").lower()
    if any(k in err for k in ("collision", "no valid", "invalid_motion_plan", "no_ik", "ik failed")):
        add(ERROR, "COLLISION_APPROACH", f"MTC error: {t['mtc_error']}")
    unknown = t.get("unknown") or ()
    zs = [] if "lift" in unknown else t.get("object_z") or []
    before_pose, after_pose = start, end
    if "xy" in unknown:   # judge as if on target, from a start far enough away to count as moved
        before_pose = [t["target_xy"][0] + 1.0, t["target_xy"][1], start[2]]
        after_pose = [*t["target_xy"], end[2]]
    if "z" in unknown:
        after_pose = [after_pose[0], after_pose[1], start[2]]
    max_z = max([z for _, z in zs], default=max(start[2], end[2]))
    v = judge_place(before_pose, after_pose, t["target_xy"], t.get("tol", 0.03), max_z=max_z,
                    reported=bool(t.get("reported_success")), require_lift="lift" not in unknown)
    gap = t.get("finger_gap") or []
    closed = t.get("closed_gap")
    # empty grasp: object never rose AND fingers closed to (near) their empty limit
    if "lift" not in unknown and closed is not None and gap and max_z - start[2] <= LIFT_MIN and min(g for _, g in gap) <= closed + 0.003:
        add(ERROR, "EMPTY_GRASP", f"fingers closed to {min(g for _, g in gap):.3f} m, object peak rise {max_z - start[2]:.3f} m")
    elif v["reason"] == "object never lifted":
        add(ERROR, "NEVER_LIFTED", f"peak rise {max_z - start[2]:.3f} m")
    rt = t.get("release_t")
    if zs and rt is not None:
        before = [z for tt, z in zs if tt <= rt]
        if before and max(before) - before[-1] > DROP_MIN and max(before) - start[2] > LIFT_MIN:
            add(ERROR, "DROPPED_IN_TRANSIT", f"fell {max(before) - before[-1]:.3f} m before release at t={rt:.2f}")
        elif before and max(before) - before[-1] > SLIP_MIN and max(before) - start[2] > LIFT_MIN:
            add(WARN, "SLIP_DURING_LIFT", f"sagged {max(before) - before[-1]:.3f} m before release at t={rt:.2f}")
    tilt = t.get("tilt_deg")
    if v["reason"] == "object not resting at table height" or (tilt is not None and tilt > TILT_MAX_DEG):
        add(ERROR, "TIP_AFTER_PLACE", ("end height not measured" if "z" in unknown else f"end z offset {end[2] - start[2]:+.3f} m")
            + (f", tilt {tilt:.0f} deg" if tilt is not None else ""))
    if v["reason"] == "object outside the target tolerance":
        add(WARN, "MISSED_TARGET", f"{_xy(end, t['target_xy']):.3f} m from target (tol {t.get('tol', 0.03)})")
    sp = t.get("scene_pose")
    if sp is not None and math.dist(sp, start) > SCENE_TOL:
        add(ERROR, "SCENE_MISMATCH", f"scene vs true pose differ by {math.dist(sp, start):.3f} m")
    if v["false_success"]:
        add(ERROR, "FALSE_SUCCESS", f"reported success; true outcome: {v['reason']}")
    return out


REQUIRED = ("start", "end", "target_xy")


def validate(t):
    """List of problems with one trial record (empty if it can be judged)."""
    bad = [f"missing field '{k}'" for k in REQUIRED if t.get(k) is None]
    for k in ("start", "end", "scene_pose"):
        v = t.get(k)
        if v is not None and not (isinstance(v, (list, tuple)) and len(v) == 3 and all(isinstance(x, (int, float)) for x in v)):
            bad.append(f"'{k}' must be [x, y, z] numbers")
    v = t.get("target_xy")
    if v is not None and not (isinstance(v, (list, tuple)) and len(v) == 2):
        bad.append("'target_xy' must be [x, y]")
    for k in ("object_z", "finger_gap"):
        v = t.get(k)
        if v is not None and not all(isinstance(p, (list, tuple)) and len(p) == 2 for p in v):
            bad.append(f"'{k}' must be a list of [t, value] pairs")
    return bad


def wilson(k, n, z=1.96):
    """95% Wilson interval for k successes in n trials."""
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def main(argv=None):
    import argparse, json
    ap = argparse.ArgumentParser(prog="graspdoc", description="diagnose pick-and-place trials (JSON list or one object)")
    ap.add_argument("trials")
    ap.add_argument("--csv", action="store_true", help="input is a UR3 benchmark CSV (see from_csv.py for assumptions)")
    ap.add_argument("--closed-joint", type=float, help="finger_joint angle (rad) of a gripper closed on nothing, enables EMPTY_GRASP from a CSV")
    ap.add_argument("--validate", action="store_true", help="only check that the records have the needed fields, then exit")
    ap.add_argument("--summary", action="store_true", help="per-code counts with 95%% Wilson intervals")
    ap.add_argument("--sweep-tol", type=float, nargs="+", metavar="M", help="re-judge with each place tolerance (m) and print the clean count")
    ap.add_argument("--quiet", action="store_true", help="print only a summary of finding counts")
    ap.add_argument("--unknown-missing", action="store_true",
                    help="with --csv: an empty or missing lifted_m or error value means not measured, not zero")
    a = ap.parse_args(argv)
    if a.unknown_missing and not a.csv:
        ap.error("--unknown-missing only applies to --csv")
    try:
        if a.csv:
            from .from_csv import trials
            data = trials(a.trials, closed_joint=a.closed_joint, unknown_missing=a.unknown_missing)
        else:
            data = json.load(open(a.trials))
    except (OSError, json.JSONDecodeError) as exc:
        ap.error(f"cannot read {a.trials}: {exc}")
    data = data if isinstance(data, list) else [data]
    if a.validate:
        n = 0
        for i, t in enumerate(data):
            for p in validate(t):
                n += 1
                print(f"trial {t.get('trial', i)}: {p}")
        print(f"{len(data)} records, {n} problems")
        return 1 if n else 0
    if a.sweep_tol:
        for tol in a.sweep_tol:
            c = sum(not diagnose({**t, "tol": tol}) and not not_judged(t) for t in data)
            print(f"tol {tol:.3f} m: clean {c}/{len(data)}")
        return 0
    bad, counts, clean, partial = 0, {}, 0, 0
    for i, t in enumerate(data):
        fs = diagnose(t)
        bad += any(f.level == ERROR for f in fs)
        skipped = not_judged(t)
        clean += not fs and not skipped
        partial += bool(skipped)
        for f in fs:
            counts[f.code] = counts.get(f.code, 0) + 1
        if not a.quiet:
            head = "" if fs else "no finding" if skipped else "ok"
            print(f"trial {t.get('trial', i)}: {head}" + (f" (not judged: {skipped})" if skipped else ""))
            for f in fs:
                print("  " + str(f))
    lo, hi = wilson(clean, len(data))
    print(f"clean (no finding) {clean}/{len(data)}, 95% Wilson interval {lo:.2f}-{hi:.2f}"
          + ("; fewer than 20 trials, do not quote a rate" if len(data) < 20 else ""))
    if partial:
        print(f"{partial} trials had something not judged; they are not counted as clean")
    if a.summary:
        for k, v in sorted(counts.items()):
            lo, hi = wilson(v, len(data))
            print(f"  {k:20} {v:4}/{len(data)}  {lo:.2f}-{hi:.2f}")
    print(f"{len(data)} trials judged, {bad} with an ERROR; " + ", ".join(f"{k}={v}" for k, v in sorted(counts.items())))
    return 1 if bad else 0
