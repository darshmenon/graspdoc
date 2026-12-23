"""Synthetic trials written by the tool's author: they check the logic, not real robots."""
from graspdoc.core import diagnose

BASE = dict(reported_success=True, mtc_error="", start=[0.3, 0, 0.05], end=[0.0, 0.3, 0.05], target_xy=[0.0, 0.3],
            tol=0.03, object_z=[[0, 0.05], [2, 0.2], [4, 0.05]])
codes = lambda t: {f.code for f in diagnose({**BASE, **t})}


def test_clean_pass():
    assert codes({}) == set()


def test_false_success_and_empty_grasp():
    c = codes(dict(end=[0.3, 0, 0.05], object_z=[[0, 0.05], [4, 0.05]], finger_gap=[[0, 0.14], [2, 0.0]], closed_gap=0.0))
    assert {"EMPTY_GRASP", "FALSE_SUCCESS"} <= c


def test_tip_after_place():
    assert "TIP_AFTER_PLACE" in codes(dict(end=[0.0, 0.3, 0.02], reported_success=True))
    assert "TIP_AFTER_PLACE" in codes(dict(tilt_deg=80))


def test_dropped_in_transit():
    assert "DROPPED_IN_TRANSIT" in codes(dict(object_z=[[0, 0.05], [1, 0.2], [2, 0.05], [3, 0.05]], release_t=2.5))


def test_scene_mismatch_and_collision():
    assert "SCENE_MISMATCH" in codes(dict(scene_pose=[0.35, 0, 0.05]))
    assert "COLLISION_APPROACH" in codes(dict(mtc_error="No valid approach: collision"))


def test_unreported_failure_is_not_false_success():
    assert "FALSE_SUCCESS" not in codes(dict(end=[0.3, 0, 0.05], reported_success=False))


def test_missing_pose():
    assert codes(dict(end=None)) == {"NO_POSE"}


def test_csv_adapter_agrees_with_csv_flag(tmp_path):
    from graspdoc.from_csv import trials
    p = tmp_path / "b.csv"
    p.write_text("gripper,object,trial,executed,success,error_xy_m,error_z_m,lifted_m,err_dx_m,err_dy_m\n"
                 "g,o,1,True,True,0.01,0.002,0.1,0.01,0.0\n"      # placed
                 "g,o,2,True,False,0.2,0.0,0.1,0.0,-0.2\n"        # 20 cm off, reported success: false success
                 "g,o,3,False,False,0.3,0.0,0.0,0.0,0.3\n")       # never executed: skipped
    ts = trials(str(p))
    assert [t["trial"] for t in ts] == [1, 2]
    assert [not diagnose(t) for t in ts] == [t["csv_success"] for t in ts]
    assert "FALSE_SUCCESS" in {f.code for f in diagnose(ts[1])}


def test_csv_new_columns_fire_empty_grasp_and_tilt(tmp_path):
    from graspdoc.from_csv import trials
    p = tmp_path / "b.csv"
    p.write_text("gripper,object,trial,executed,success,error_xy_m,error_z_m,lifted_m,err_dx_m,err_dy_m,finger_joint_max_rad,tilt_deg\n"
                 "g,o,1,True,False,0.2,0.0,0.0,0.2,0.0,0.69,2\n"      # closed fully, never lifted
                 "g,o,2,True,False,0.01,0.0,0.1,0.01,0.0,0.40,75\n")   # holding, then toppled
    ts = trials(str(p), closed_joint=0.7)
    assert "EMPTY_GRASP" in {f.code for f in diagnose(ts[0])}
    assert "TIP_AFTER_PLACE" in {f.code for f in diagnose(ts[1])}


def test_wilson():
    from graspdoc.core import wilson
    lo, hi = wilson(9, 44)
    assert 0.10 < lo < 0.21 < hi < 0.35
    assert wilson(0, 0) == (0.0, 1.0)


def test_example_record_is_valid_and_clean():
    import json, pathlib
    from graspdoc.core import validate
    t = json.load(open(pathlib.Path(__file__).parent / "example_trial.json"))
    assert validate(t) == [] and diagnose(t) == []


def test_validate_reports_bad_fields():
    from graspdoc.core import validate
    assert validate({"start": [0, 0], "end": [0, 0, 0]}) == ["missing field 'target_xy'", "'start' must be [x, y, z] numbers"]


def test_slip_during_lift_is_a_warning_not_a_drop():
    t = dict(reported_success=True, start=[0, 0, 0], end=[0.3, 0, 0], target_xy=[0.3, 0], tol=0.03,
             object_z=[[0, 0], [1, 0.10], [2, 0.085], [3, 0]], release_t=2.5)
    codes = {f.code for f in diagnose(t)}
    assert "SLIP_DURING_LIFT" in codes and "DROPPED_IN_TRANSIT" not in codes
