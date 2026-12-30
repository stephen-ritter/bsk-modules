"""The tracker behind the lidar and a live scryer; skipped unless ``SCRYER`` names the binary."""

import os

import numpy as np
import pytest
import world
from Basilisk.simulation import simpleNav
from Basilisk.utilities import macros
from bench import LARGE

from bsk_modules import tracker

pytestmark = pytest.mark.skipif("SCRYER" not in os.environ, reason="SCRYER names no renderer")


def test_follows_the_station_while_the_tug_crosses_in_front():
    with world.renderer() as port:
        sim = world.build(port, image_every=50.0, columns=192, rows=192, rangeNoiseStd=0.02)
        craft = {sc.ModelTag: sc for sc in sim.craft}
        own = simpleNav.SimpleNav()
        own.scStateInMsg.subscribeTo(craft["chaser"].scStateOutMsg)
        sim.AddModelToTask("tick", own)
        unit = tracker.LidarTracker()
        unit.boxes = LARGE
        unit.r_SB_B = world.SENSOR
        unit.scanInMsg.subscribeTo(sim.scanner.scanOutMsg)
        unit.attInMsg.subscribeTo(own.attOutMsg)
        unit.transInMsg.subscribeTo(own.transOutMsg)
        sim.AddModelToTask("tick", unit)
        sim.InitializeSimulation()
        hits = []
        for second in range(1, 31):
            sim.ConfigureStopTime(macros.sec2nano(second))
            sim.ExecuteSimulation()
            track = unit.trackOutMsg.read()
            here, there = (craft[n].scStateOutMsg.read() for n in ("chaser", "station"))
            hits.append(track.hits)
            if second > 5:
                assert track.valid, second
                place = np.array(there.r_BN_N) - np.array(here.r_BN_N)
                motion = np.array(there.v_BN_N) - np.array(here.v_BN_N)
                assert np.linalg.norm(np.array(track.r_TB_N) - place) < 0.03, second
                assert np.linalg.norm(np.array(track.v_TB_N) - motion) < 0.005, second
    assert min(hits) < 0.7 * max(hits), hits
