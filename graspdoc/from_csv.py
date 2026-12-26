"""Turn a UR3 benchmark CSV (testing/benchmark_*.csv) into graspdoc trials.

The CSV has no start pose, so the pick point is ASSUMED `pick_offset_m` (default 0.20, from the 2F-140 cylinder
analysis) from the target along x. A pipeline that executed and ended near its start is then "not moved". Orientation and
finger gap are not in the CSV, so TIP is read from end height only and EMPTY_GRASP cannot fire. `reported_success` is
`executed`: in those runs MTC's retry wrapper only ended when it reported success.

By default an empty or `nan` `lifted_m` counts as 0.0 (never lifted). With `unknown_missing`, an empty, `nan` or absent
`lifted_m`, `error_z_m` or position error is marked not measured and the judgments that need it are skipped.
"""
import csv


def _number(r, key):
    return None if r.get(key) in (None, "", "nan") else float(r[key])


def trials(path, pick_offset_m=0.20, closed_joint=None, unknown_missing=False):
    out = []
    for r in csv.DictReader(open(path)):
        ex = r["executed"] == "True"
        if not ex:
            continue   # never ran: nothing to judge
        extra = {}
        if unknown_missing:
            dx, dy, radial = _number(r, "err_dx_m"), _number(r, "err_dy_m"), _number(r, "error_xy_m")
            lifted, ez = _number(r, "lifted_m"), _number(r, "error_z_m")
            if dx is None or dy is None:
                dx, dy = radial, 0.0
            unknown = [k for k, v in (("lift", lifted), ("xy", dx), ("z", ez)) if v is None]
            if unknown:
                extra["unknown"] = unknown
            dx, dy, ez = dx or 0.0, dy if dx is not None else 0.0, ez or 0.0
        else:
            dx, dy = float(r.get("err_dx_m") or 0), float(r.get("err_dy_m") or 0)
            if not r.get("err_dx_m"):
                dx, dy = float(r["error_xy_m"]), 0.0
            lifted = float(r["lifted_m"]) if r.get("lifted_m") not in (None, "", "nan") else 0.0
            ez = float(r["error_z_m"])
        fj, tilt = r.get("finger_joint_max_rad"), r.get("tilt_deg")
        if tilt not in (None, "", "nan"):
            extra["tilt_deg"] = float(tilt)
        if closed_joint is not None and fj not in (None, "", "nan"):
            # finger_joint grows as the gripper closes: reaching `closed_joint` means it closed on nothing.
            # Encoded as a gap series: 0.0 when fully closed, 1.0 otherwise (graspdoc only reads the minimum).
            extra["finger_gap"] = [[0, 1.0], [1, 0.0 if float(fj) >= closed_joint - 0.02 else 1.0]]
            extra["closed_gap"] = 0.0
        out.append(dict(trial=int(r["trial"]), reported_success=True, mtc_error="",
                        start=[pick_offset_m, 0.0, 0.0], end=[dx, dy, ez], target_xy=[0.0, 0.0], tol=0.02,
                        object_z=[[0, 0.0], [1, lifted or 0.0], [2, ez]], csv_success=r["success"] == "True", **extra))
    return out
