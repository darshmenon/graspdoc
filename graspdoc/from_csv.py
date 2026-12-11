"""Turn a UR3 benchmark CSV (testing/benchmark_*.csv) into graspdoc trials.

The CSV has no start pose, so the pick point is ASSUMED `pick_offset_m` (default 0.20, from the 2F-140 cylinder
analysis) from the target along x. A pipeline that executed and ended near its start is then "not moved". Orientation and
finger gap are not in the CSV, so TIP is read from end height only and EMPTY_GRASP cannot fire. `reported_success` is
`executed`: in those runs MTC's retry wrapper only ended when it reported success.
"""
import csv


def trials(path, pick_offset_m=0.20, closed_joint=None):
    out = []
    for r in csv.DictReader(open(path)):
        ex = r["executed"] == "True"
        if not ex:
            continue   # never ran: nothing to judge
        dx, dy = float(r.get("err_dx_m") or 0), float(r.get("err_dy_m") or 0)
        if not r.get("err_dx_m"):
            dx, dy = float(r["error_xy_m"]), 0.0
        lifted = float(r["lifted_m"]) if r.get("lifted_m") not in (None, "", "nan") else 0.0
        ez = float(r["error_z_m"])
        extra = {}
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
                        object_z=[[0, 0.0], [1, lifted], [2, ez]], csv_success=r["success"] == "True", **extra))
    return out
