"""Evidence gates for forward travel unobserved by the scan matcher."""
import math

import pytest

from rover_navigation.forward_travel import ForwardTravelConsistency


START = 1_795_000_000_950_000_000
STEP = 100_000_000


def feed(detector, index, camera_speed, lidar_speed, ratio=.2):
    stamp = START+index*STEP
    detector.record('visual', stamp, camera_speed, .1)
    detector.record('lidar', stamp, lidar_speed, .1)
    return detector.uncertain_lidar(True, ratio)


def test_disabled_weighting_preserves_mapping_measurements_and_keeps_no_history():
    detector = ForwardTravelConsistency(enabled=False)
    for i in range(50):
        stamp = START + i * STEP
        assert not detector.record('visual', stamp, .35, .1)
        assert not detector.record('lidar', stamp, .01, .1)
        assert not detector.uncertain_lidar(True, .2)
    for source, track in detector.tracks.items():
        detector.omit(source, stamp)
        assert not track.intervals and track.cutoff_ns is None


@pytest.mark.parametrize('sign', (1, -1))
def test_needs_two_complete_windows_in_the_same_direction(sign):
    detector = ForwardTravelConsistency()
    for i in range(35):
        assert not feed(detector, i, sign*.30, sign*.03)
    for i in range(35, 41):
        accepted = feed(detector, i, sign*.30, sign*.03)
    assert accepted
    # A recent but only partial camera or scan interval cannot establish a new discrepancy.
    for source in ('visual', 'lidar'):
        detector.reset(source)
        assert not detector.uncertain_lidar(True, .2)


@pytest.mark.parametrize('camera_speed,lidar_speed', [
    (.20, .03), (.30, .05), (.3, .29), (.0, .0), (.01, -.01), (-.2, -.02)
])
def test_no_degradation_at_travel_boundaries_or_regular_motion(camera_speed, lidar_speed):
    detector = ForwardTravelConsistency()
    for i in range(51):
        assert not feed(detector, i, camera_speed, lidar_speed)


def test_direction_must_persist_across_both_windows_and_while_applying():
    detector = ForwardTravelConsistency()
    for i in range(20):
        assert not feed(detector, i, -.30, 0.)
    for i in range(20, 41):
        assert not feed(detector, i, .30, 0.)
    for i in range(41, 70):
        applies = feed(detector, i, .30, 0.)
    assert applies
    assert not feed(detector, 70, -.30, 0.)


def test_only_weak_scan_with_current_camera_and_speed_above_floor_is_reweighted():
    detector = ForwardTravelConsistency()
    for i in range(41):
        feed(detector, i, .30, .03)
    for ratio in (0., -.1, .30, .8, math.nan, math.inf):
        assert not detector.uncertain_lidar(True, ratio)
    assert detector.uncertain_lidar(True, .2999)
    assert not detector.uncertain_lidar(False, .2)
    assert not feed(detector, 41, .15, .03)


def test_withdraws_when_laser_recovers_or_camera_goes_missing():
    detector = ForwardTravelConsistency()
    for i in range(41):
        feed(detector, i, .3, .03)
    for i in range(41, 65):
        applies = feed(detector, i, .30, .28)
    assert not applies
    for i in range(65, 80):
        assert not feed(detector, i, .3, .03)
    for i in range(80, 125):
        applies = feed(detector, i, .3, .03)
    assert applies
    for i in range(125, 130):
        detector.record('lidar', START+i*STEP, .03, .1)
    # A half-second separation is already too old.
    assert not detector.uncertain_lidar(True, .2)
    detector.record('visual', START+130*STEP, .3, .1)
    assert not detector.uncertain_lidar(True, .2)


def test_no_interpolation_through_loss_clock_reset_or_unbounded_message_burst():
    detector = ForwardTravelConsistency()
    for i in range(41):
        feed(detector, i, .3, .02)
    detector.record('visual', START+40*STEP-1, .3, .1)
    assert not detector.uncertain_lidar(True, .2)
    for i in range(41, 90):
        feed(detector, i, .3, .03)
    assert detector.uncertain_lidar(True, .2)
    detector.record('lidar', START+90*STEP, math.nan, .1)
    assert not detector.uncertain_lidar(True, .2)
    for i in range(1000):
        detector.record('visual', START+90*STEP+i, .3, 1e-9)
    assert len(detector.tracks['visual'].intervals) <= 256
    assert not detector.uncertain_lidar(True, .2)


def test_integrates_only_time_common_to_both_sensors():
    detector = ForwardTravelConsistency()
    # A missing native scan leaves a hole. Multiplying that source's reported
    # speed by the entire window or extrapolating the camera would change the result.
    for i in range(1, 21):
        detector.record('visual', START+i*STEP, .3, .1)
        if i <= 4:
            continue
        detector.record('lidar', START+i*STEP, .025, .1)
    assert detector.travel(START, START+2_000_000_000)[:2] == pytest.approx((.48, .04))
    # Exactly 80% common coverage qualifies; remove one measured nanosecond.
    other = ForwardTravelConsistency()
    for i in range(1, 21):
        other.record('visual', START+i*STEP, .3, .1)
        if i >= 5:
            other.record('lidar', START+i*STEP, .025, .099999999 if i == 5 else .1)
    assert other.travel(START, START+2_000_000_000) is None


def test_rejected_lidar_interval_is_not_zero_speed_or_an_interpolation_bridge():
    detector = ForwardTravelConsistency()
    for i in range(21):
        feed(detector, i, .30, .03)
    for i in range(21, 41):
        stamp = START+i*STEP
        detector.record('visual', stamp, .30, .1)
        if i in (25, 26):
            detector.omit('lidar', stamp)
        elif i == 27:
            # A longer accepted average overlaps previously discarded timestamps.
            detector.record('lidar', stamp, .03, .3)
        else:
            detector.record('lidar', stamp, .03, .1)
    assert detector.travel(START + 2_000_000_000, START + 4_000_000_000)[:2] == pytest.approx(
        (0.54, 0.054)
    )
    # Camera dropout invalidates all previously accumulated visual evidence.
    detector.omit('visual', START+41*STEP)
    assert not detector.uncertain_lidar(True, .2)


@pytest.mark.parametrize('invalid', [0., -.1, math.nan, math.inf, .6])
def test_unusable_camera_interval_cannot_trigger_weighting(invalid):
    detector = ForwardTravelConsistency()
    for i in range(41):
        feed(detector, i, .30, .03)
    assert not detector.record('visual', START+41*STEP, .3, invalid)
    assert not detector.uncertain_lidar(True, .2)


def test_overlapping_reports_do_not_count_the_same_span_twice():
    detector = ForwardTravelConsistency()
    for i in range(1, 21):
        stamp = START+i*STEP
        detector.record('visual', stamp, .3, .15)
        detector.record('lidar', stamp, .02, .2)
    assert detector.travel(START, START+20*STEP)[:2] == pytest.approx((.60, .04))


@pytest.mark.parametrize('first_lidar_after_gap,expected', [(23, True), (24, False)])
def test_staggered_sensor_gaps_across_window_boundary(first_lidar_after_gap, expected):
    detector = ForwardTravelConsistency()
    for index in range(1, 41):
        stamp = START + index * STEP
        if index < 18 or index > 20:
            detector.record('visual', stamp, .35, .1)
        if index <= 20 or index >= first_lidar_after_gap:
            detector.record('lidar', stamp, .01, .1)
    # Each window has at least 85% coverage. Adjacent omissions in different
    # sensors must still count as one contiguous gap across the midpoint.
    assert detector.uncertain_lidar(True, .2) is expected
