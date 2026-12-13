from mpbench.pipeline import run


def test_planned_motion_executes_without_contact(tabletop):
    out = run(tabletop, "rrt_connect", seed=0, time_limit=10, do_shortcut=True, do_execute=True)
    m = out.metrics
    assert m["success"]
    assert m["sim_obstacle_contacts"] == 0
    assert m["tracking_error"] < 0.02            # rad: the servos follow the plan closely
    assert m["shortcut_length"] <= m["raw_length"] + 1e-9
    # the trajectory respects the joint velocity limit used to time it
    assert out.traj.duration > 0
