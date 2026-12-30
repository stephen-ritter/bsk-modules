"""The lidar against a live scryer. ``SCRYER`` names the binary; without it these are skipped."""

import os

import numpy as np
import pytest
import world
from PIL import Image

pytestmark = pytest.mark.skipif("SCRYER" not in os.environ, reason="SCRYER names no renderer")

STATION, TUG = world.NAMES.index("station"), world.NAMES.index("tug")


@pytest.fixture(scope="module")
def flight(tmp_path_factory):
    """Twelve seconds with an image and a scan each second."""
    images = tmp_path_factory.mktemp("images")
    with world.renderer(images) as port:
        seen = world.fly(world.build(port, image_every=1.0), 12)
    pictures = [
        np.array(Image.open(f).convert("RGB")).astype(int) for f in sorted(images.glob("*.png"))
    ]
    assert len(pictures) == len(seen) == 12
    return seen, pictures


def at_beams(scan, picture):
    """The picture's pixel under each beam."""
    column, row = world.pixels_of(scan.azimuth, scan.elevation)
    last = world.PIXELS - 1
    return picture[np.floor(row).astype(int).clip(0, last), np.floor(column).astype(int).clip(0, last)]


def covered(pixels):
    return pixels.max(axis=1) > 12


def red(pixels):
    r, g, b = pixels.T
    return covered(pixels) & (r > 2.5 * g) & (r > 2.5 * b)


def agreement(a, b):
    return (a & b).sum() / (a | b).sum()


def near_an_edge(mask, reach=2):
    """Beams within ``reach`` beams of where ``mask`` changes."""
    grid = mask.reshape(world.PIXELS, world.PIXELS)
    grown, shrunk = grid.copy(), grid.copy()
    for down in range(-reach, reach + 1):
        for across in range(-reach, reach + 1):
            moved = np.roll(grid, (down, across), (0, 1))
            grown |= moved
            shrunk &= moved
    return (grown & ~shrunk).ravel()


def test_beams_meet_what_the_camera_sees_from_the_same_place(flight):
    for scan, picture in zip(*flight):
        pixels = at_beams(scan, picture)
        met = scan.true_range > 0
        assert agreement(met, covered(pixels)) > 0.97, scan.time
        stray = (met != covered(pixels)) & ~near_an_edge(met)
        assert stray.sum() < 20, f"{stray.sum()} beams disagree off the edges at {scan.time} s"


def test_the_tug_hides_the_station_where_the_camera_shows_it_does(flight):
    for scan, picture in zip(*flight):
        pixels = at_beams(scan, picture)
        assert agreement(scan.vehicle == TUG, red(pixels)) > 0.97, scan.time
    seen, _ = flight
    hidden = [(scan.vehicle == STATION).sum() for scan in seen]
    assert min(hidden) < 0.7 * max(hidden), hidden


def test_a_scan_matches_its_own_second_and_not_the_next(flight):
    seen, pictures = flight
    for scan, own, after in zip(seen, pictures, pictures[1:]):
        met = scan.vehicle == TUG
        assert agreement(met, red(at_beams(scan, own))) > 0.97
        assert agreement(met, red(at_beams(scan, after))) < 0.85


def test_scans_do_not_depend_on_when_images_are_taken(flight):
    with world.renderer() as port:
        # vizInterface sends the scene for its first eleven passes, and then for images only.
        seldom = world.fly(world.build(port, image_every=50.0), 20)
    with world.renderer() as port:
        often = world.fly(world.build(port, image_every=1.0), 20)
    for a, b in zip(seldom, often):
        np.testing.assert_array_equal(a.true_range, b.true_range, err_msg=f"{a.time} s")
    assert (seldom[-1].true_range != seldom[-2].true_range).any()


def test_the_report_adds_noise_and_drops_weak_returns():
    settings = {"columns": 96, "rows": 96, "RNGSeed": 7, "rangeNoiseStd": 0.02, "whiteRange": 100.0}
    with world.renderer() as port:
        (scan, *_) = world.fly(world.build(port, image_every=1.0, **settings), 2)
    with world.renderer() as port:
        (again, *_) = world.fly(world.build(port, image_every=1.0, **settings), 2)
    np.testing.assert_array_equal(scan.range, again.range)
    returned = scan.range > 0
    error = scan.range[returned] - scan.true_range[returned]
    assert abs(error.mean()) < 0.004 and 0.017 < error.std() < 0.023, (error.mean(), error.std())
    dropped = (scan.true_range > 0) & ~returned
    assert dropped.any() and (scan.intensity[returned] >= 1.0).all()
    assert scan.incidence[dropped].mean() < scan.incidence[returned].mean()


def test_a_biased_instrument_offsets_every_return():
    with world.renderer() as port:
        (scan, *_) = world.fly(
            world.build(port, image_every=1.0, columns=32, rows=32, rangeBias=0.3), 2)
    returned = scan.range > 0
    assert returned.any()
    np.testing.assert_allclose(scan.range[returned] - scan.true_range[returned], 0.3, atol=1e-9)


def test_a_blind_instrument_scans_on_without_returns():
    with world.renderer() as port:
        seen = world.fly(world.build(port, image_every=1.0, columns=32, rows=32, lost=True), 3)
    assert [scan.time for scan in seen] == [1.0, 2.0, 3.0]
    assert all((scan.range == 0).all() and (scan.true_range > 0).any() for scan in seen)


def test_a_missing_renderer_stops_the_run_with_the_reason():
    from Basilisk.architecture import messaging

    from bsk_modules import lidar

    scanner = lidar.Lidar()
    scanner.endpoint, scanner.timeout, scanner.carrier = "tcp://127.0.0.1:9", 0.2, "alone"
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    scanner.addVehicle("alone", state)
    scanner.Reset(0)
    with pytest.raises(Exception, match="did not answer|takes the scan"):
        scanner.UpdateState(int(1e9))
