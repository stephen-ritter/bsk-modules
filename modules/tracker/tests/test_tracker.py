"""The tracker against the truth, on scans that ``bench`` computes."""

import numpy as np
import pytest
from bench import LARGE, SMALL, Craft, fly

TILTED = [0.12, 0.2, 0.28]
CUBE = [[0, 0, 0, 1.5, 1.5, 1.5]]


def worst(steps, after):
    """Largest place [m] and motion [m/s] errors once ``after`` seconds have gone."""
    late = [s for s in steps if s.time > after]
    assert all(s.track.valid for s in late), "the track was dropped"
    return (
        max(np.linalg.norm(s.place_error) for s in late),
        max(np.linalg.norm(s.motion_error) for s in late),
    )


@pytest.mark.parametrize(
    "distance, span, sigma, boxes",
    [
        (200, 0.05, TILTED, SMALL),
        (100, 0.05, TILTED, SMALL),
        (30, 0.09, [0, 0, 0], SMALL),  # one face square on
        (30, 0.09, [0, 0, 0.4142], SMALL),  # along its arrays
        (8, 0.33, TILTED, SMALL),
        (8, 0.12, TILTED, SMALL),  # wider than the view
        (60, 0.15, TILTED, LARGE),
    ],
)
def test_holds_a_still_target_to_a_centimetre(distance, span, sigma, boxes):
    steps = fly([Craft([0, distance, 0], sigma=sigma, boxes=boxes)], 30, span=span)
    place, motion = worst(steps, 10)
    assert place < 0.01 and motion < 0.001, (place, motion)
    assert steps[-1].on


@pytest.mark.parametrize("scan_every", [1.0, 5.0])
def test_follows_a_target_that_tumbles_and_closes(scan_every):
    target = Craft([0, 40, 0], [0.02, -0.1, 0], TILTED, [0.05, 0.07, 0.01])
    place, motion = worst(fly([target], 120, span=0.12, scan_every=scan_every), 30)
    assert place < 0.01 and motion < 0.001, (place, motion)


@pytest.mark.parametrize("distance", [45, 22, 7])
def test_takes_every_scan_of_a_target_whose_edges_lie_along_the_beam_grid(distance):
    target = Craft([0, distance, 0], sigma=[0, 0, 0.4142], rate=[0, 0, 0.00108])
    steps = fly([target], 100, span=0.9, count=320, seed=7)[8:]
    refused = [s.time for s in steps if s.track.sinceMeasurement > 0.01]
    assert not refused and all(s.on for s in steps), refused
    assert worst(steps, 0)[0] < 0.04


def test_states_its_place_in_the_targets_hill_frame():
    steps = fly([Craft([0, 100, 0], [0, -0.1, 0.02], TILTED)], 60)
    last = steps[-1]
    np.testing.assert_allclose(last.relative.r_DC_H, last.truth_hill[:3], atol=0.01)
    np.testing.assert_allclose(last.relative.v_DC_H, last.truth_hill[3:], atol=0.001)


def test_its_uncertainty_covers_its_error():
    for seed in range(4):
        steps = fly([Craft([0, 100, 0], sigma=TILTED)], 60, seed=seed, attitude_error=2e-4,
                    attitudeNoise=2e-4)
        off = np.array([np.r_[s.place_error, s.motion_error] for s in steps[20:]])
        size = np.array([s.track.covariance.reshape(6, 6).diagonal() for s in steps[20:]])
        assert (off**2 / size).mean() < 3.0, seed


@pytest.mark.parametrize(
    "other", [Craft([2.5, 30, 0], boxes=LARGE), Craft([2.2, 40, 0.3], boxes=CUBE)]
)
def test_picks_its_target_beside_another_vehicle(other):
    place, _ = worst(fly([Craft([0, 40, 0], sigma=TILTED), other], 30, span=0.25), 5)
    assert place < 0.01, place


def test_holds_on_while_another_vehicle_passes_in_front():
    passing = Craft([-3, 25, 0], [0.1, 0, 0], boxes=CUBE)
    steps = fly([Craft([0, 40, 0], sigma=TILTED), passing], 60, span=0.15)
    assert min(s.track.hits for s in steps[5:]) < 12, "nothing hid the target"
    assert worst(steps, 5)[0] < 0.01


def test_does_not_take_another_shape_for_its_target():
    # A box hides the target from every beam.
    hidden = Craft([0, 40, 0], boxes=[[0, 0, 0, 0.5, 0.5, 0.5], [0.4, 0, 0, 0.6, 0.02, 0.4]])
    steps = fly([hidden, Craft([0, 38, 0], sigma=[0.1, 0.2, 0.1], boxes=CUBE)], 5, span=0.15)
    assert not any(s.track.valid for s in steps), [s.track.fitQuality for s in steps]


def test_coasts_through_an_outage_and_then_says_it_is_too_old():
    target = Craft([0, 100, 0], [0, -0.1, 0], TILTED)
    steps = {s.time: s for s in fly([target], 120, blind=[(60, 110)])}
    assert steps[89].on and steps[89].track.sinceMeasurement == pytest.approx(30.0)
    assert not steps[95].on and steps[95].track.valid
    assert np.linalg.norm(steps[109].place_error) < 0.05
    assert steps[112].on


def test_forgets_an_estimate_after_a_long_outage_and_finds_the_target_again():
    steps = fly([Craft([0, 50, 0], sigma=TILTED)], 60, span=0.08, blind=[(20, 50)], dropAfter=20.0)
    assert not steps[45].track.valid
    assert steps[-1].on and np.linalg.norm(steps[-1].place_error) < 0.01


@pytest.mark.parametrize("by", [0.3, 1.0, 3.0])
def test_starts_over_when_the_scans_show_the_target_elsewhere(by):
    target = Craft([0, 12, 0], sigma=TILTED)
    steps = {s.time: s for s in fly([target], 90, span=0.4, offset=[(0, 50, by)])}
    assert steps[45].place_error @ steps[45].place_error > (0.7 * by) ** 2, "never misled"
    assert steps[70].on and np.linalg.norm(steps[70].place_error) < 0.02, steps[70]


def test_a_burn_of_the_carrier_does_not_disturb_the_track():
    burns = {20: [0.0, 0.1, 0.0], 40: [0.05, 0.0, 0.0]}
    _, motion = worst(fly([Craft([0, 50, 0], sigma=TILTED)], 60, span=0.08, burns=burns), 10)
    assert motion < 0.002, motion


def test_follows_a_target_that_thrusts_when_told_it_may():
    target = Craft([0, 100, 0], sigma=TILTED, thrust=[0.0, -0.0015, 0.0])
    steps = fly([target], 100, scan_every=5.0, accelNoise=0.002)
    place, motion = worst(steps, 20)
    assert place < 0.03 and motion < 0.01, (place, motion)
    assert all(s.on for s in steps if s.time > 20)


def test_is_not_usable_once_scans_disagree_with_it():
    target = Craft([0, 100, 0], sigma=TILTED, thrust=[0.0, -0.0015, 0.0])
    steps = fly([target], 100)
    off = [np.linalg.norm(s.place_error) for s in steps if s.on]
    assert off and max(off) < 0.05, off
    assert any(not s.on for s in steps if s.time > 10), "it never doubted itself"


@pytest.mark.parametrize("scan_every, late", [(1.0, 1.0), (5.0, 3.0)])
def test_allows_for_a_scan_that_comes_late(scan_every, late):
    target = Craft([0, 50, 0], [0.02, -0.1, 0], TILTED)
    steps = fly([target], 100, span=0.08, scan_every=scan_every, late=late)
    place, motion = worst(steps, 30)
    assert place < 0.01 and motion < 0.001, (place, motion)


def test_the_same_flight_gives_the_same_track():
    first, second = (fly([Craft([0, 50, 0], sigma=TILTED)], 10, span=0.08) for _ in range(2))
    for a, b in zip(first, second):
        np.testing.assert_array_equal(a.track.r_TB_N, b.track.r_TB_N)


@pytest.mark.parametrize(
    "boxes, why",
    [([[1, 2, 3]], "six numbers"), ([[0, 0, 0, 1, 0, 1]], "more than zero")],
)
def test_refuses_a_shape_it_cannot_use(boxes, why):
    with pytest.raises(Exception, match=why):
        fly([Craft([0, 50, 0])], 1, boxes=boxes)
