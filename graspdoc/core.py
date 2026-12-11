"""ROS-free diagnosis of one pick-and-place trial from true poses. Read-only: it never trusts what MTC reported.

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
"""
import math
import os
import sys
from dataclasses import dataclass

sys.path.insert(0, os.environ.get("SHARED_JUDGE", os.path.expanduser("~/shared_judge")))
from truepose import judge_place  # noqa: E402

ERROR, WARN = "ERROR", "WARN"
LIFT_MIN, SCENE_TOL, TILT_MAX_DEG, DROP_MIN = 0.03, 0.02, 30.0, 0.03   # starting values, not from hardware

HINTS = {
    "FALSE_SUCCESS": "Pipeline said success but the object did not end where it should. Judge by true pose, not the action result.",
    "EMPTY_GRASP": "Fingers closed fully and the object never rose: grasp missed it. Check object pose error, TCP offset, grasp width.",
    "NEVER_LIFTED": "Object moved or stayed without being carried. Check finger contact and friction, and lift distance.",
    "DROPPED_IN_TRANSIT": "Object rose, then fell before release. Check grip force, grasp height on the object, transit speed.",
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


def diagnose(t):
    out = []
    add = lambda lvl, code, msg: out.append(Finding(lvl, code, msg))
    start, end = t.get("start"), t.get("end")
    if start is None or end is None:
        return [Finding(ERROR, "NO_POSE", "start or end object pose missing")]
    err = (t.get("mtc_error") or "").lower()
    if any(k in err for k in ("collision", "no valid", "invalid_motion_plan", "no_ik", "ik failed")):
        add(ERROR, "COLLISION_APPROACH", f"MTC error: {t['mtc_error']}")
    zs = t.get("object_z") or []
    max_z = max([z for _, z in zs], default=max(start[2], end[2]))
    v = judge_place(start, end, t["target_xy"], t.get("tol", 0.03), max_z=max_z, reported=bool(t.get("reported_success")))
    gap = t.get("finger_gap") or []
    closed = t.get("closed_gap")
    # empty grasp: object never rose AND fingers closed to (near) their empty limit
    if closed is not None and gap and max_z - start[2] <= LIFT_MIN and min(g for _, g in gap) <= closed + 0.003:
        add(ERROR, "EMPTY_GRASP", f"fingers closed to {min(g for _, g in gap):.3f} m, object peak rise {max_z - start[2]:.3f} m")
    elif v["reason"] == "object never lifted":
        add(ERROR, "NEVER_LIFTED", f"peak rise {max_z - start[2]:.3f} m")
    rt = t.get("release_t")
    if zs and rt is not None:
        before = [z for tt, z in zs if tt <= rt]
        if before and max(before) - before[-1] > DROP_MIN and max(before) - start[2] > LIFT_MIN:
            add(ERROR, "DROPPED_IN_TRANSIT", f"fell {max(before) - before[-1]:.3f} m before release at t={rt:.2f}")
    tilt = t.get("tilt_deg")
    if v["reason"] == "object not resting at table height" or (tilt is not None and tilt > TILT_MAX_DEG):
        add(ERROR, "TIP_AFTER_PLACE", f"end z offset {end[2] - start[2]:+.3f} m" + (f", tilt {tilt:.0f} deg" if tilt is not None else ""))
    if v["reason"] == "object outside the target tolerance":
        add(WARN, "MISSED_TARGET", f"{_xy(end, t['target_xy']):.3f} m from target (tol {t.get('tol', 0.03)})")
    sp = t.get("scene_pose")
    if sp is not None and math.dist(sp, start) > SCENE_TOL:
        add(ERROR, "SCENE_MISMATCH", f"scene vs true pose differ by {math.dist(sp, start):.3f} m")
    if v["false_success"]:
        add(ERROR, "FALSE_SUCCESS", f"reported success; true outcome: {v['reason']}")
    return out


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
    ap.add_argument("--quiet", action="store_true", help="print only a summary of finding counts")
    a = ap.parse_args(argv)
    if a.csv:
        from .from_csv import trials
        data = trials(a.trials, closed_joint=a.closed_joint)
    else:
        data = json.load(open(a.trials))
    data = data if isinstance(data, list) else [data]
    bad, counts, clean = 0, {}, 0
    for i, t in enumerate(data):
        fs = diagnose(t)
        bad += any(f.level == ERROR for f in fs)
        clean += not fs
        for f in fs:
            counts[f.code] = counts.get(f.code, 0) + 1
        if not a.quiet:
            print(f"trial {t.get('trial', i)}: " + ("ok" if not fs else ""))
            for f in fs:
                print("  " + str(f))
    lo, hi = wilson(clean, len(data))
    print(f"clean (no finding) {clean}/{len(data)}, 95% Wilson interval {lo:.2f}-{hi:.2f}"
          + ("; fewer than 20 trials, do not quote a rate" if len(data) < 20 else ""))
    print(f"{len(data)} trials judged, {bad} with an ERROR; " + ", ".join(f"{k}={v}" for k, v in sorted(counts.items())))
    return 1 if bad else 0
