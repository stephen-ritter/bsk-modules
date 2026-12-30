"""A Basilisk world of four vehicles that a scryer renderer draws and a lidar scans.

``chaser`` carries the lidar and a camera at the same point, both looking along its x axis.
Ahead of it a red ``tug`` crosses in front of a ``station``, and ``visitor`` stands beside
them, all turning.
"""

import contextlib
import dataclasses
import math
import os
import pathlib
import socket
import subprocess
import time

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.simulation import camera, gravityEffector, spacecraft
from Basilisk.utilities import SimulationBaseClass, macros, simIncludeGravBody, vizSupport

from bsk_modules import lidar

PIXELS = 512
FOV = 0.35  # [rad]
SENSOR = [1.5, 0.0, 0.0]  # [m] ahead of the chaser's hull
ORBIT = np.array([7.0e6, 0.0, 0.0])  # [m]
SPEED = np.array([0.0, 7546.0, 0.0])  # [m/s]

# name: position relative to the chaser in its body frame [m], velocity [m/s],
# attitude, body rate [rad/s]
VEHICLES = {
    "chaser": ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
    "station": ([60.0, 1.0, 0.0], [0.0, 0.0, 0.0], [0.1, 0.2, 0.3], [0.0, 0.05, 0.1]),
    "tug": ([35.0, -1.5, 0.4], [0.0, 0.25, 0.0], [0.2, -0.1, 0.1], [0.1, 0.0, 0.2]),
    "visitor": ([50.0, -5.5, -2.0], [0.0, 0.0, 0.0], [0.0, 0.3, 0.1], [0.05, 0.1, 0.0]),
}
NAMES = list(VEHICLES)

# The chaser's x axis lies along the inertial y axis.
DCM_NC = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
QUARTER = [0.0, 0.0, math.tan(math.pi / 8)]


@dataclasses.dataclass
class Seen:
    """One scan: what the lidar reported, what its beams truly met and the vehicles' states."""

    time: float
    azimuth: np.ndarray
    elevation: np.ndarray
    range: np.ndarray
    intensity: np.ndarray
    true_range: np.ndarray
    incidence: np.ndarray
    vehicle: np.ndarray
    answer_s: float
    states: dict


@contextlib.contextmanager
def renderer(dump=None):
    """A scryer of its own, from the binary ``SCRYER`` names; gives its port."""
    binary = pathlib.Path(os.environ["SCRYER"])
    with socket.socket() as free:
        free.bind(("127.0.0.1", 0))
        port = free.getsockname()[1]
    command = [str(binary), "--bind", f"tcp://127.0.0.1:{port}"]
    if dump is not None:
        command += ["--dump-images", str(dump)]
    assets = os.environ.get("SCRYER_ASSETS")
    if assets:
        command += ["--assets", assets]
    process = subprocess.Popen(command)
    try:
        time.sleep(1.5)
        if process.poll() is not None:
            raise RuntimeError(f"scryer ended with {process.returncode}")
        yield port
    finally:
        process.terminate()
        process.wait(10)


def _body(msg, name, position):
    payload = messaging.SpicePlanetStateMsgPayload()
    payload.PlanetName = name
    payload.PositionVector = position
    payload.J20002Pfix = np.eye(3).tolist()
    msg.write(payload, 0)


def build(port, *, image_every, columns=PIXELS, rows=PIXELS, beams_span=FOV, scan_every=1.0,
          **settings):
    """The world, ready to run."""
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("world")
    process.addTask(sim.CreateNewTask("tick", macros.sec2nano(1.0)))

    earth_msg, sun_msg = messaging.SpicePlanetStateMsg(), messaging.SpicePlanetStateMsg()
    _body(earth_msg, "Earth", [0.0, 0.0, 0.0])
    _body(sun_msg, "Sun", [3.0e10, -1.4e11, 4.0e10])
    bodies = simIncludeGravBody.gravBodyFactory()
    earth = bodies.createCustomGravObject("Earth", mu=3.986004418e14)
    sun = bodies.createCustomGravObject("Sun", mu=1.32712440018e20)
    earth.isCentralBody = True
    earth.planetBodyInMsg.subscribeTo(earth_msg)
    sun.planetBodyInMsg.subscribeTo(sun_msg)

    craft = []
    for name, (position, velocity, sigma, rate) in VEHICLES.items():
        sc = spacecraft.Spacecraft()
        sc.ModelTag = name
        sc.hub.mHub = 500.0
        sc.hub.r_CN_NInit = (ORBIT + DCM_NC @ position).tolist()
        sc.hub.v_CN_NInit = (SPEED + DCM_NC @ velocity).tolist()
        sc.hub.sigma_BNInit = QUARTER if name == "chaser" else sigma
        sc.hub.omega_BN_BInit = rate
        sc.gravField.gravBodies = gravityEffector.GravBodyVector([earth])
        sim.AddModelToTask("tick", sc)
        craft.append(sc)

    vizSupport.enableUnityVisualization(sim, "tick", craft, saveFile=None, noDisplay=True)
    viz = sim.vizMessenger
    viz.reqPortNumber = str(port)
    vizSupport.createCustomModel(viz, "CUBE", ["chaser"])
    vizSupport.createCustomModel(viz, "CYLINDER", ["tug"], scale=[1.6, 1.6, 1.6],
                                 color=[220, 20, 20, 255])
    vizSupport.createCustomModel(viz, "CUBE", ["visitor"], scale=[3.0, 1.0, 2.0],
                                 color=[30, 90, 220, 255])

    cam = camera.Camera()
    cam.ModelTag = "camera"
    cam.cameraID = 1
    cam.cameraIsOn = 1
    cam.parentName = "chaser"
    cam.resolution = [PIXELS, PIXELS]
    cam.fieldOfView = FOV
    cam.renderRate = int(macros.sec2nano(image_every))
    cam.cameraPos_B = SENSOR
    # Boresight along x, image right along -y, image down along -z.
    cam.sigma_CB = _mrp(np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]]))
    viz.addCamMsgToModule(cam.cameraConfigOutMsg)
    cam.imageInMsg.subscribeTo(viz.opnavImageOutMsgs[0])
    sim.AddModelToTask("tick", cam)

    scanner = lidar.Lidar()
    scanner.ModelTag = "lidar"
    scanner.endpoint = f"tcp://127.0.0.1:{port}"
    scanner.carrier = "chaser"
    scanner.r_SB_B = SENSOR
    scanner.columns, scanner.rows = columns, rows
    scanner.azimuthSpan = scanner.elevationSpan = beams_span
    scanner.scanPeriod = scan_every
    for name, value in settings.items():
        setattr(scanner, name, value)
    for sc in craft:
        scanner.addVehicle(sc.ModelTag, sc.scStateOutMsg)
    # After vizInterface, whose first pass gives the renderer its scene.
    sim.AddModelToTask("tick", scanner)

    sim.scanner = scanner
    sim.craft = craft
    sim.keep = (earth_msg, sun_msg, bodies, cam)
    return sim


def fly(sim, seconds):
    """Run the world from its start; gives each second's scan, its truth and the states."""
    sim.InitializeSimulation()
    seen = []
    for second in range(seconds + 1):
        sim.ConfigureStopTime(macros.sec2nano(second))
        sim.ExecuteSimulation()
        if second:
            scan, truth = sim.scanner.scanOutMsg.read(), sim.scanner.truthOutMsg.read()
            states = {sc.ModelTag: sc.scStateOutMsg.read() for sc in sim.craft}
            seen.append(Seen(
                scan.scanTime,
                *(np.array(v) for v in (scan.azimuth, scan.elevation, scan.range, scan.intensity)),
                *(np.array(v) for v in (truth.range, truth.incidence, truth.vehicle)),
                truth.answerTime,
                {n: (np.array(s.r_BN_N), np.array(s.sigma_BN)) for n, s in states.items()},
            ))
    return seen


def _mrp(dcm):
    from Basilisk.utilities import RigidBodyKinematics

    return RigidBodyKinematics.C2MRP(dcm).tolist()


def pixels_of(azimuth, elevation):
    """The camera's column and row that each beam looks at, as fractions of a pixel."""
    focal = PIXELS / 2 / math.tan(FOV / 2)
    column = PIXELS / 2 - focal * np.tan(azimuth)
    row = PIXELS / 2 - focal * np.tan(elevation) / np.cos(azimuth)
    return column, row
