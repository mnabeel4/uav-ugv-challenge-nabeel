from uav_ugv_tracker.mission import Config, Mission, State, Target, enu_ned, fresh


def test_takeoff_search_then_acquire():
    mission = Mission((1., 2., 3.))
    assert mission.step(0., (1., 2., 3.), None).position == (1., 2., 8.)
    assert mission.state is State.TAKEOFF
    assert mission.step(1., (1., 2., 8.), None).position == (3., 2., 8.)
    assert mission.state is State.SEARCH
    command = mission.step(2., (1., 2., 8.), Target((4., 6., 3.), 2.))
    assert mission.state is State.TRACK
    assert command.position == (4., 6., 8.)


def test_stale_hold_search_and_reacquisition():
    mission = Mission((0., 0., 0.))
    uav = (1., 2., 5.)
    pose = Target((4., 5., 0.), 1.)
    mission.step(2., uav, pose)
    assert mission.state is State.TRACK
    assert mission.step(2.01, uav, pose).position == uav
    assert mission.state is State.HOLD
    assert mission.step(3., (1.1, 2., 5.), pose).position == uav
    assert mission.step(4.02, uav, pose).position == (3., 2., 5.)
    assert mission.state is State.SEARCH
    assert mission.step(4.1, uav, Target((5., 6., 0.), 4.1)).position == (5., 6., 5.)
    assert mission.state is State.TRACK


def test_fast_dropout_recovers_directly_from_hold():
    mission = Mission((0., 0., 0.))
    uav = (0., 0., 5.)
    mission.step(0., uav, Target((1., 1., 0.), 0.))
    mission.step(1.01, uav, None)
    assert mission.state is State.HOLD
    mission.step(1.1, uav, Target((1.5, 1.5, 0.), 1.1))
    assert mission.state is State.TRACK


def test_assist_then_land_and_wait_for_disarm():
    mission = Mission((0., 0., 0.), Config(assist_time=2.))
    p = (3., 2., 0.)
    assert mission.step(0., (3., 2., 5.), Target(p, 0.), goal=True).position == (3., 2., 1.5)
    assert mission.state is State.ASSIST
    mission.step(1., (3., 2., 1.5), Target(p, 1.), goal=True)
    assert not mission.step(2.9, (3., 2., 1.5), Target(p, 2.9), goal=True).request_land
    assert mission.step(3., (3., 2., 1.5), Target(p, 3.), goal=True).position == (4., 2., 1.5)
    assert mission.step(3.5, (4., 2., 1.5), Target(p, 3.5), goal=True).request_land
    assert mission.state is State.LAND
    mission.step(4., (4., 2., 0.), None, landed=True)
    assert mission.state is State.LAND
    assert mission.step(4.1, (4., 2., 0.), None, landed=True, armed=False).position is None
    assert mission.state is State.DONE


def test_dropout_during_assist_never_requests_landing():
    mission = Mission((0., 0., 0.))
    p = (0., 0., 0.)
    mission.step(0., (0., 0., 5.), Target(p, 0.), goal=True)
    command = mission.step(2., (0., 0., 2.), Target(p, 0.), goal=True)
    assert mission.state is State.HOLD
    assert command.position == (0., 0., 2.)
    assert not command.request_land


def test_enu_ned_swaps_axes_and_negates_altitude():
    enu = (4., 2., 5.)
    assert enu_ned(enu) == (2., 4., -5.)
    assert enu_ned(enu_ned(enu)) == enu


def test_timestamp_boundary_and_future_rejection():
    assert fresh(5., 4., 1.)
    assert not fresh(5.001, 4., 1.)
    assert not fresh(4., 5., 1.)
