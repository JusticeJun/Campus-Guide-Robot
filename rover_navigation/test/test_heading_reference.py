"""Delayed heading must correct drift without a pose jump or false turn."""
import math
import pytest
from rover_navigation.heading_reference import HeadingReference


def test_delayed_turn_compares_at_acquisition_time_and_wraps():
    ref = HeadingReference()
    for i in range(41):
        t = i*.05
        yaw = math.atan2(math.sin(3.1+.2*t), math.cos(3.1+.2*t))
        ref.record(t, .4*t, 0., yaw)
    assert ref.observe(1.2, .48, 0., 3.1+.2*1.2)
    assert ref.step(2.05, .05) == pytest.approx(0., abs=1e-10)
    assert not ref.disagreement_latched


def test_correction_is_bounded_and_not_reapplied_across_camera_delay():
    ref = HeadingReference()
    for i in range(41):
        ref.record(i*.05, 0., 0., 0.)
    assert ref.observe(1.5, 0., 0., -.1)
    assert ref.step(2.05, .05) == pytest.approx(-.0015)
    ref.record(2.05, 0., 0., -.0015)
    assert ref.observe(1.6, 0., 0., -.1)
    assert ref.error == pytest.approx(-.0985)
    assert ref.step(3.2, .05) == 0.  # Observation expires at its original stamp.


def test_reference_reset_expires_pending_correction():
    ref = HeadingReference()
    ref.record(1., 0., 0., 0.)
    ref.record(1.1, 0., 0., 0.)
    assert ref.observe(1.05, 0., 0., .1)
    ref.reset_reference()
    assert ref.step(1.2, .1) == 0.


def test_camera_arriving_before_filter_waits_for_acquisition_history():
    ref = HeadingReference()
    ref.record(1., 0., 0., 0.)
    ref.record(1.05, 0., 0., 0.)
    assert not ref.observe(1.08, 0., 0., .1)
    assert ref.step(1.06, .01) == 0.
    ref.record(1.10, 0., 0., 0.)
    assert ref.accepted == 1 and ref.step(1.15, .05) > 0.


@pytest.mark.parametrize('angle', [.3, -.3])
def test_persistent_heading_disagreement_skips_correction_and_recovers(angle):
    ref = HeadingReference()
    ref.record(0., 0., 0., 0.)
    for i in range(1, 51):
        t = i * .05
        ref.record(t, 0., 0., 0.)
        assert not ref.observe(t, 0., 0., angle)
        assert ref.step(t, .05) == 0.
    assert ref.yaw_error == pytest.approx(angle)
    assert ref.disagreement_latched
    ref.record(2.55, 0., 0., 0.)
    assert ref.observe(2.55, 0., 0., .1)
    assert ref.step(2.55, .05) > 0.


def test_stale_duplicate_and_gap_measurements_do_not_change_heading():
    ref = HeadingReference()
    ref.record(1., 0., 0., 0.)
    ref.record(2., 0., 0., 0.)
    assert not ref.observe(1.5, 0., 0., .1)
    ref.record(2.1, 0., 0., 0.)
    assert ref.observe(2.05, 0., 0., .1)
    assert not ref.observe(2.05, 0., 0., -.1)
    assert not ref.observe(4., 0., 0., -.1)
    assert ref.step(4.1, .05) == 0.
    # A rejected future timestamp must not poison the monotonic reference gate.
    assert ref.observe(2.08, 0., 0., .05)
