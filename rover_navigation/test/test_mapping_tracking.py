from rover_navigation.mapping_tracking import TrackingState


def test_camera_failure_and_recovery_remain_visible_independently_of_fusion():
    state = TrackingState()
    assert state.display(0)[0] == 'waiting'
    state.update(False, 200, 1.)
    assert state.display(1.1)[0] == 'tracking'
    state.update(True, 0, 1.2)
    assert state.display(1.2)[0] == 'lost'
    state.update(True, 0, 1.3)
    assert state.failures == 1
    state.update(False, 180, 1.4)
    assert state.display(1.4)[0] == 'tracking'
    assert state.last_failure == 1.2 and state.failures == 1
    assert state.display(3.)[0] == 'stale'
    state.update(False, 180, 3.1)
    assert state.display(3.1, sample_age=2.)[0] == 'stale'
    state.update(False, 0, 3.2)
    assert state.display(3.2)[0] == 'initializing'
