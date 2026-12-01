"""The visual reference reports persistent disagreement while corrections continue."""
import pytest

from rover_navigation.heading_reference import HeadingReference


@pytest.mark.parametrize('fresh,lateral,deadline', [
    (True, .50, None), (True, .55, 20.), (True, -.60, 20.),
    (True, .601, 1.), (False, -.46, 1.), (False, .45, None),
])
def test_lateral_thresholds_are_diagnostic(fresh, lateral, deadline):
    ref = HeadingReference(lambda _: fresh)
    ref.record(9.9, 0., lateral, 0.)
    for i in range(251):
        elapsed = i / 10
        stamp = 10. + elapsed
        ref.record(stamp, 0., lateral, 0.)
        assert ref.observe(stamp, 0., 0., 0.)
        assert ref.lateral_error == pytest.approx(lateral)
        assert ref.disagreement_latched == (deadline is not None and elapsed >= deadline)


def test_lost_tracker_shortens_diagnostic_deadline():
    fresh = True
    ref = HeadingReference(lambda _: fresh)
    ref.record(0., 0., 0., 0.)
    for i in range(1, 16):
        stamp = i / 10
        ref.record(stamp, 0., .55, 0.)
        assert ref.observe(stamp, 0., 0., 0.)
    assert not ref.disagreement_latched
    fresh = False
    ref.check_grace_deadline(1.6)
    assert ref.disagreement_latched
