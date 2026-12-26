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


def csv_trials(tmp_path, rows, **kw):
    from graspdoc.from_csv import trials
    p = tmp_path / "u.csv"
    p.write_text("trial,executed,success,error_xy_m,error_z_m,lifted_m\n" + rows)
    return trials(str(p), **kw)


def test_empty_lift_is_zero_by_default_and_unknown_when_asked(tmp_path):
    from graspdoc.core import not_judged
    rows = "1,True,True,0.01,0.0,\n"
    assert {f.code for f in diagnose(csv_trials(tmp_path, rows)[0])} == {"NEVER_LIFTED", "FALSE_SUCCESS"}
    t = csv_trials(tmp_path, rows, unknown_missing=True)[0]
    assert diagnose(t) == [] and not_judged(t) == "lift, empty grasp, drop"


def test_unknown_lift_still_judges_the_position(tmp_path):
    t = csv_trials(tmp_path, "1,True,False,0.3,0.0,nan\n", unknown_missing=True)[0]
    assert {f.code for f in diagnose(t)} == {"MISSED_TARGET", "FALSE_SUCCESS"}


def test_unknown_errors_skip_miss_and_height(tmp_path):
    t = csv_trials(tmp_path, "1,True,True,,,0.1\n", unknown_missing=True)[0]
    assert t["unknown"] == ["xy", "z"] and diagnose(t) == []
    t = csv_trials(tmp_path, "1,True,True,,,0.0\n", unknown_missing=True)[0]
    assert {f.code for f in diagnose(t)} == {"NEVER_LIFTED", "FALSE_SUCCESS"}


def test_absent_columns_are_unknown_and_not_counted_clean(tmp_path, capsys):
    from graspdoc.core import main
    p = tmp_path / "u.csv"
    p.write_text("trial,executed,success\n1,True,True\n")
    assert main([str(p), "--csv", "--unknown-missing"]) == 0
    out = capsys.readouterr().out
    assert "trial 1: no finding (not judged: lift" in out and "clean (no finding) 0/1" in out


def test_unreadable_input_is_a_message_not_a_traceback(tmp_path, capsys):
    import pytest
    from graspdoc.core import main
    (tmp_path / "bad.json").write_text("{")
    for name in ("missing.json", "bad.json"):
        with pytest.raises(SystemExit) as e:
            main([str(tmp_path / name)])
        assert e.value.code == 2 and "cannot read" in capsys.readouterr().err
