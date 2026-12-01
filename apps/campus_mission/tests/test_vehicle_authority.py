import pytest
from campus_mission.vehicle_authority import VehicleAuthority, OVERRIDE


def state(armed=False, mode='HOLD', connected=True):
    return dict(armed=armed, mode=mode, connected=connected)


def test_web_changes_do_not_revoke_preparation_but_manual_disarm_does():
    a = VehicleAuthority()
    a.observe(state())
    with a.expect(0, mode='GUIDED'):
        a.observe(state(mode='GUIDED'))
    with a.expect(0, armed=True):
        a.observe(state(True, 'GUIDED'))
    a.check(0)
    a.observe(state(False, 'GUIDED'))
    with pytest.raises(RuntimeError, match=OVERRIDE):
        a.check(0)
    a.check(a.revision)  # A NEW explicit request may start from current state.


@pytest.mark.parametrize('changed', [state(True), state(mode='MANUAL')])
def test_qgc_arming_or_mode_during_web_wait_invalidates_old_request(changed):
    a = VehicleAuthority(); a.observe(state())
    a.observe(changed)
    with pytest.raises(RuntimeError, match=OVERRIDE):
        with a.expect(0, mode='GUIDED'):
            pytest.fail('An old request must not send another command')


def test_mode_takeover_during_arm_response_and_reconnect_invalidate_request():
    a = VehicleAuthority(); a.observe(state(mode='GUIDED'))
    with a.expect(0, armed=True):
        a.observe(state(False, 'MANUAL'))
        a.observe(state(True, 'MANUAL'))
        with pytest.raises(RuntimeError, match=OVERRIDE): a.check(0)
    revision = a.revision
    a.observe(state(connected=False)); a.observe(state())
    with pytest.raises(RuntimeError, match=OVERRIDE): a.check(revision)


def test_expected_service_reconnect_preserves_manual_override_detection():
    authority = VehicleAuthority()
    stopped = {'connected': True, 'armed': False, 'mode': 'HOLD'}
    authority.observe(stopped)
    authority.expect_reconnect(0)
    authority.observe({'connected': False})
    authority.observe(stopped)
    assert authority.revision == 0
    authority.expect_reconnect(0)
    authority.observe({'connected': False})
    authority.observe({**stopped, 'mode': 'MANUAL'})
    assert authority.revision == 1


def test_new_request_after_stale_publisher_survives_initial_disconnected_sample():
    authority = VehicleAuthority()
    authority.observe(state())
    old_revision = authority.revision
    # status() expires an absent publisher before returning control_revision.
    authority.observe({'connected': False})
    with pytest.raises(RuntimeError, match=OVERRIDE):
        authority.check(old_revision)
    new_revision = authority.revision
    authority.observe({'connected': False})
    authority.observe(state())
    authority.check(new_revision)


@pytest.mark.parametrize('numeric,named', [('CMODE(0)', 'MANUAL'), ('CMODE(4)', 'HOLD'),
                                         ('CMODE(15)', 'GUIDED')])
def test_numeric_heartbeat_then_decoded_mode_is_not_operator_takeover(numeric, named):
    a = VehicleAuthority()
    a.observe(state(connected=False, mode=''))
    a.observe(state(mode=numeric))
    a.observe(state(mode=named))
    a.check(0)
    assert a.last_change is None
    with a.expect(0, mode='GUIDED'):
        a.observe(state(mode='CMODE(15)'))
        a.observe(state(mode='GUIDED'))
    with a.expect(0, armed=True):
        a.observe(state(True, 'GUIDED'))
    a.check(0)


@pytest.mark.parametrize('changed', [state(mode='CMODE(4)'), state(mode='CMODE(99)'),
                                    state(True, 'MANUAL')])
def test_actual_mode_or_arm_change_after_first_numeric_heartbeat_revokes(changed):
    a = VehicleAuthority()
    a.observe(state(mode='CMODE(0)'))
    a.observe(changed)
    with pytest.raises(RuntimeError, match=OVERRIDE):
        a.check(0)
    assert a.last_change['before']['mode'] == 'MANUAL'
    assert a.last_change['revision'] == a.revision
