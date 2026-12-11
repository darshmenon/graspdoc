"""Place judge by true object pose. Copied from shared_judge/truepose.py (same rules) so graspdoc has no outside dependency."""
import math


def judge_place(before, after, target_xy, tol, max_z=None, reported=False, require_lift=True,
                moved_min=0.05, lift_min=0.03, rest_z_tol=0.01, gross_miss=0.05):
    """Return dict(success, reason, false_success). `reason` is '' on success.

    The place surface is at the pick surface height, so a resting object is back at its start z.
    false_success: a pipeline said success (`reported`) but the object shows otherwise, apart from
    a plain imprecise miss (under `gross_miss`). An unreadable pose proves nothing either way.
    """
    if before is None or after is None:
        return dict(success=False, reason='no object pose', false_success=False)
    moved = math.hypot(after[0] - before[0], after[1] - before[1]) > moved_min
    miss = math.hypot(after[0] - target_xy[0], after[1] - target_xy[1])
    if not moved:
        reason = 'object not moved'
    elif require_lift and (max_z is None or not max_z - before[2] > lift_min):
        reason = 'object never lifted'
    elif not abs(after[2] - before[2]) < rest_z_tol:
        reason = 'object not resting at table height'
    elif not miss < tol:
        reason = 'object outside the target tolerance'
    else:
        reason = ''
    imprecise = reason == 'object outside the target tolerance' and miss < gross_miss
    return dict(success=not reason, reason=reason,
                false_success=bool(reported and reason and not imprecise))
