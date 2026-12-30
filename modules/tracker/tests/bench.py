"""A carrier and other vehicles on two-body orbits, scanned by a lidar computed here.

The scan does not use the tracker's own geometry, so an error there shows.
"""

import dataclasses
import types

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.architecture.swig_common_model import DoubleVector
from Basilisk.utilities import RigidBodyKinematics as rbk

from bsk_modules import messaging as extension
from bsk_modules import tracker

MU = 3.986004418e14
R0, V0 = np.array([7.0e6, 0.0, 0.0]), np.array([0.0, 7546.0, 0.0])

# Center then size of each box: orrery's 2 m spacecraft, and scryer's placeholder.
SMALL = [[0, 0, 0, 0.8, 0.8, 1.0], [0.7, 0, 0, 0.6, 0.02, 0.5], [-0.7, 0, 0, 0.6, 0.02, 0.5]]
LARGE = [[0, 0, 0, 2.6, 2.4, 3.1], [0, 0, -0.9, 5.0, 5.7, 0.06]]


@dataclasses.dataclass
class Craft:
    """A vehicle: where it is from the carrier's start, how it moves and turns, its boxes."""

    place: list
    motion: list = dataclasses.field(default_factory=lambda: [0.0, 0.0, 0.0])
    sigma: list = dataclasses.field(default_factory=lambda: [0.0, 0.0, 0.0])
    rate: list = dataclasses.field(default_factory=lambda: [0.0, 0.0, 0.0])
    boxes: list = dataclasses.field(default_factory=lambda: SMALL)
    thrust: list = dataclasses.field(default_factory=lambda: [0.0, 0.0, 0.0])  # [m/s^2]


@dataclasses.dataclass
class Step:
    """One tick: the tracker's messages beside the truth."""

    time: float
    track: object
    relative: object
    on: bool
    place: np.ndarray
    motion: np.ndarray
    truth_hill: np.ndarray
    pointing: object
    pointing_on: bool
    attitude: np.ndarray  # the target's true [BN]
    spin: np.ndarray  # and body rate [rad/s]

    @property
    def place_error(self):
        return self.track.r_TB_N - self.place

    @property
    def motion_error(self):
        return self.track.v_TB_N - self.motion

    @property
    def turn_error(self):
        """The turn from the true attitude to the estimate [rad], in the target's body frame."""
        return rbk.C2PRV(rbk.MRP2C(self.pointing.sigma_BN) @ self.attitude.T)

    @property
    def spin_error(self):
        return self.pointing.omega_BN_B - self.spin


def copied(payload):
    """The payload's values, which outlast its message."""
    names = [n for n in dir(type(payload)) if isinstance(getattr(type(payload), n), property)]
    return types.SimpleNamespace(**{
        n: np.array(v) if hasattr(v := getattr(payload, n), "__len__") else v
        for n in names if n != "thisown"
    })


def orbit(state, dt):
    """Two-body motion over ``dt`` in one Runge-Kutta step."""

    def slope(s):
        return np.concatenate((s[3:], -MU * s[:3] / np.linalg.norm(s[:3]) ** 3))

    a = slope(state)
    b = slope(state + 0.5 * dt * a)
    c = slope(state + 0.5 * dt * b)
    return state + dt / 6 * (a + 2 * b + 2 * c + slope(state + dt * c))


def rays(count, span):
    angle = span * (np.arange(count) / (count - 1) - 0.5)
    up, across = (a.ravel() for a in np.meshgrid(angle, angle, indexing="ij"))
    beams = np.c_[np.cos(up) * np.cos(across), np.cos(up) * np.sin(across), np.sin(up)]
    return across, up, beams


def met(origin, beams, boxes):
    """Distance along each beam to the nearest of the boxes, infinite for none."""
    nearest = np.full(len(beams), np.inf)
    for box in np.asarray(boxes, dtype=float):
        with np.errstate(divide="ignore", invalid="ignore"):
            low = (box[:3] - box[3:] / 2 - origin) / beams
            high = (box[:3] + box[3:] / 2 - origin) / beams
        enter = np.nanmax(np.minimum(low, high), axis=1)
        leave = np.nanmin(np.maximum(low, high), axis=1)
        hit = (enter < leave) & (enter > 0)
        nearest[hit] = np.minimum(nearest[hit], enter[hit])
    return nearest


def pointing(line):
    """[BN] with the body x axis along ``line``."""
    x = line / np.linalg.norm(line)
    y = np.cross([0.0, 0.0, 1.0], x)
    y /= np.linalg.norm(y)
    return np.array([x, y, np.cross(x, y)])


def fly(craft, seconds, *, tick=1.0, scan_every=1.0, count=128, span=0.05, noise=0.02, seed=1,
        burns=None, blind=(), offset=(), attitude_error=0.0, late=0.0, **settings):
    """Fly ``craft``, the first of them the target, and give a ``Step`` for every tick.

    ``burns`` maps a time to the carrier's velocity change; ``blind`` lists spans of time
    without returns and ``offset`` spans with every range so many metres long;
    ``late`` is how old a scan is when the tracker gets it.
    """
    rng = np.random.default_rng(seed)
    unit = tracker.LidarTracker()
    unit.boxes = craft[0].boxes
    unit.rangeNoiseStd = noise
    for name, value in settings.items():
        setattr(unit, name, value)
    scans = extension.LidarScanMsg()
    attitudes, places = messaging.NavAttMsg(), messaging.NavTransMsg()
    unit.scanInMsg.subscribeTo(scans)
    unit.attInMsg.subscribeTo(attitudes)
    unit.transInMsg.subscribeTo(places)

    own = np.concatenate((R0, V0))
    states = [np.concatenate((R0 + c.place, V0 + c.motion)) for c in craft]
    turns = [rbk.MRP2C(np.array(c.sigma, dtype=float)) for c in craft]
    across, up, beams = rays(count, span)
    gained = np.zeros(3)
    held, steps = [], []
    before = pointing(states[0][:3] - own[:3])
    unit.Reset(0)
    next_scan = scan_every
    for k in range(1, int(round(seconds / tick)) + 1):
        now = k * tick
        own = orbit(own, tick)
        states = [
            orbit(s, tick) + np.r_[np.multiply(c.thrust, tick**2 / 2), np.multiply(c.thrust, tick)]
            for c, s in zip(craft, states)
        ]
        turns = [
            rbk.PRV2C(np.array(c.rate, dtype=float) * tick + 1e-15) @ t
            for c, t in zip(craft, turns)
        ]
        dcm_bn = pointing(states[0][:3] - own[:3])
        for at, dv in (burns or {}).items():
            if abs(at - now) < tick / 2:
                own[3:] += dv
                gained = gained + dcm_bn @ np.asarray(dv, dtype=float)
        nanos = int(round(now * 1e9))
        place = messaging.NavTransMsgPayload()
        place.timeTag, place.r_BN_N, place.v_BN_N = now, own[:3].tolist(), own[3:].tolist()
        place.vehAccumDV = gained.tolist()
        places.write(place, nanos)
        attitude = messaging.NavAttMsgPayload()
        wrong = rbk.PRV2C(attitude_error * rng.standard_normal(3) + 1e-15)
        attitude.timeTag, attitude.sigma_BN = now, rbk.C2MRP(wrong @ dcm_bn).tolist()
        attitude.omega_BN_B = (rbk.C2PRV(dcm_bn @ before.T) / tick).tolist()
        before = dcm_bn
        attitudes.write(attitude, nanos)
        if now >= next_scan - 1e-9:
            next_scan += scan_every
            distance = np.full(len(beams), np.inf)
            for c, state, turn in zip(craft, states, turns):
                into = turn @ dcm_bn.T
                origin = turn @ (own[:3] - state[:3])
                distance = np.minimum(distance, met(origin, beams @ into.T, c.boxes))
            seen = np.isfinite(distance) & (not any(a <= now < b for a, b in blind))
            long = sum(by for a, b, by in offset if a <= now < b)
            reading = np.where(seen, distance + long + noise * rng.standard_normal(len(beams)), 0.0)
            scan = extension.LidarScanMsgPayload()
            scan.scanTime = now
            scan.azimuth, scan.elevation = DoubleVector(across), DoubleVector(up)
            scan.range = DoubleVector(reading)
            scan.intensity = DoubleVector(np.where(seen, 9.0, 0.0))
            held.append((now + late, scan))
        while held and held[0][0] <= now + 1e-9:
            scans.write(held.pop(0)[1], nanos)
        unit.UpdateState(nanos)
        steps.append(Step(now, copied(unit.trackOutMsg.read()), copied(unit.relOutMsg.read()),
                          bool(unit.statusOutMsg.read().deviceStatus),
                          states[0][:3] - own[:3], states[0][3:] - own[3:],
                          hill(states[0], own), copied(unit.attOutMsg.read()),
                          bool(unit.attStatusOutMsg.read().deviceStatus), turns[0],
                          np.array(craft[0].rate, dtype=float)))
    return steps


def hill(target, own):
    """The carrier's place and motion in the target's Hill frame."""
    r, v = target[:3], target[3:]
    momentum = np.cross(r, v)
    dcm = np.array([r / np.linalg.norm(r), np.zeros(3), momentum / np.linalg.norm(momentum)])
    dcm[1] = np.cross(dcm[2], dcm[0])
    place = dcm @ (own[:3] - r)
    turning = np.array([0, 0, np.linalg.norm(momentum) / (r @ r)])
    return np.concatenate((place, dcm @ (own[3:] - v) - np.cross(turning, place)))
