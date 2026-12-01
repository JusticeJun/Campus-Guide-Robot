"""Delayed registration must not reset AI handoff travel or look newly captured."""
import pytest

from rover_navigation.registration_progress import RegistrationProgress


def travel(progress, start, end, speed=1.):
    for tick in range(round(start*20), round(end*20)+1):
        t = tick/20
        progress.record_odometry(t, speed*t, 0.)


def test_slow_match_counts_travel_since_acquisition_not_computation_finished():
    progress = RegistrationProgress()
    travel(progress, 1., 5.)
    progress.observe(2., 5., True)
    state = progress.snapshot(5.1)
    assert state['last_registration_processing_delay_s'] == 3.
    assert state['last_registration_age_s'] == pytest.approx(3.1)
    assert state['distance_since_registration_m'] == pytest.approx(3.)
    assert state['remaining_distance_m'] == pytest.approx(27.)
    assert state['last_registration_stamp_ns'] == 2_000_000_000


def test_intermittent_matches_age_as_odometry_continues_without_fabricated_renewal():
    progress = RegistrationProgress()
    travel(progress, 1., 3.)
    progress.observe(2., 3., True)
    travel(progress, 3., 50.)
    progress.observe(49., 50., False)
    state = progress.snapshot(50.)
    assert state['registration_state'] == 'odometry_tracking'
    assert state['last_registration_age_s'] == 48.
    assert state['latest_processing_delay_s'] == 1.
    assert state['distance_since_registration_m'] == pytest.approx(48.)
    assert state['remaining_distance_m'] == 0.
    assert len(progress.history) <= 202


def test_duplicate_pose_and_info_and_old_messages_do_not_refresh_registration():
    progress = RegistrationProgress()
    travel(progress, 1., 5.)
    progress.observe(3., 4., True)
    progress.observe(3., 5., True)
    progress.observe(2., 5., True)
    progress.observe(4., 5., False)
    state = progress.snapshot(5.)
    assert state['last_registration_processing_delay_s'] == 1.
    assert state['distance_since_registration_m'] == pytest.approx(2.)
    assert state['remaining_distance_m'] == pytest.approx(28.)
    assert state['registration_state'] == 'odometry_tracking'


def test_old_missing_history_and_unobserved_motion_do_not_grant_new_resume_distance():
    progress = RegistrationProgress()
    travel(progress, 10., 12.)
    progress.observe(2., 12., True)
    assert progress.snapshot(12.)['remaining_distance_m'] == 0.
    progress.observe(11., 12., True)
    assert progress.snapshot(12.)['remaining_distance_m'] == pytest.approx(29.)
    travel(progress, 14., 15.)  # No knowledge of motion during this gap.
    assert progress.snapshot(15.)['remaining_distance_m'] == 0.
    progress.observe(14.5, 15., True)
    assert progress.snapshot(15.)['remaining_distance_m'] == pytest.approx(29.5)


@pytest.mark.parametrize('stamp', [0., -1., float('nan'), float('inf'), 20.])
def test_invalid_or_future_event_does_not_establish_timing_evidence(stamp):
    progress = RegistrationProgress()
    travel(progress, 1., 2.)
    progress.observe(stamp, 2., True)
    assert progress.snapshot(2.)['last_registration_age_s'] is None
    assert progress.snapshot(2.)['remaining_distance_m'] == 0.


def test_camera_event_before_next_odom_sample_resolves_without_extrapolation():
    progress = RegistrationProgress()
    travel(progress, 1., 2.)
    progress.observe(2.025, 2.03, True)
    assert progress.snapshot(2.03)['remaining_distance_m'] == 0.
    progress.record_odometry(2.05, 2.05, 0.)
    assert progress.snapshot(2.05)['remaining_distance_m'] == pytest.approx(29.975)


def test_capture_odometry_interpolates_position_and_wrapped_yaw_without_latest_pose_substitution():
    import math
    progress = RegistrationProgress()
    progress.record_odometry(2., 1., 2., math.pi-.02)
    progress.record_odometry(2.1, 1.2, 2.4, -math.pi+.02)
    progress.record_odometry(2.2, 100., 200., 0.)
    pose = progress.pose_at(2.05)
    assert pose[:2] == pytest.approx([1.1, 2.2])
    assert abs(pose[2]) == pytest.approx(math.pi)
    assert progress.pose_at(1.) is None
