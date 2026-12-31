# Tracker

Finds a vehicle of known shape in a lidar's scans and follows it.
It reads the scan and the carrier's own navigation, and never the target's true state.

- `trackOutMsg`: the target's position and velocity from the carrier, inertial axes, with
  their covariance, the age of the last scan taken and how well the shape fits.
- `relOutMsg`: the carrier about the target, in the target's Hill frame.
- `statusOutMsg`: on while the estimate is fit to steer on. It goes off while the speed is not
  yet settled, when two scans running disagree with the estimate and once it is older than `maxCoast`.

Three scans running that show the shape clearly somewhere else start the estimate over there.

- `attOutMsg`: the target's attitude and body rate, as Basilisk's navigation message.
- `attStatusOutMsg`: on while those are fit to use. They settle nearer in than the position:
  with a beam every 0.16 degrees, about 45 m from a 2 m spacecraft.

A shape that looks the same after half a turn cannot tell its ends apart. The first attitude is
the one nearest `sigma_TH`, the attitude the target is meant to hold in its Hill frame, and each
later one is the nearest to the last. A target more than a quarter turn from `sigma_TH` is taken
for the look-alike nearer to it.

How it works:

1. A scan's returns are split into objects with at least `objectGap` between them.
2. The target's shape, given as boxes, is laid on each. The one it fits is the target, so
   another vehicle in view is told apart by shape.
3. The fit gives the target's center, though a scan sees only the near side. The outline is laid
   between beams that met the target and neighbours that did not.
4. A Kalman filter turns centers into position and velocity. Between scans it uses gravity's
   difference between the two vehicles and the carrier's own thrust.
5. A second one turns fitted attitudes into attitude and body rate.

```python
from bsk_modules import tracker

unit = tracker.LidarTracker()
unit.boxes = [[0, 0, 0, 0.8, 0.8, 1.0], [0.7, 0, 0, 0.6, 0.02, 0.5]]  # center, then size
unit.scanInMsg.subscribeTo(scanner.scanOutMsg)
unit.attInMsg.subscribeTo(nav.attOutMsg)
unit.transInMsg.subscribeTo(nav.transOutMsg)
sim.AddModelToTask("tick", unit)  # after the lidar and the navigation
```

In an orrery scenario:

```toml
[[spacecraft.modules]]
module = "bsk_modules.tracker.LidarTracker"
name = "tracker"
priority = -3

[spacecraft.modules.inputs]
scanInMsg = "chief_lidar.scanOutMsg"
attInMsg = "chief_nav.attOutMsg"
transInMsg = "chief_nav.transOutMsg"

[spacecraft.modules.settings]
boxes = [
  [0.0, 0.0, 0.0, 0.8, 0.8, 1.0],
  [0.7, 0.0, 0.0, 0.6, 0.02, 0.5],
  [-0.7, 0.0, 0.0, 0.6, 0.02, 0.5],
]
sigma_SB = [0.0, -0.41421356237, 0.0]
r_SB_B = [0.0, 0.0, 0.8]
accelNoise = 0.002
```

Give `sigma_SB`, `r_SB_B`, `rangeNoiseStd` and `rangeNoiseRatio` the lidar's own values, and
`mu` that of the body orbited. `accelNoise` is as much as the target's thrust can accelerate it;
the default is for a target that only drifts, and refuses scans of one that manoeuvres.

The tracker sees the target through the carrier's own navigation. Give `attitudeNoise` the
jitter of the carrier's attitude from one scan to the next, and `thrustNoise` and `accelNoise`
the errors of its measured velocity change; left at their defaults beside a worse navigation, it
refuses good scans. A constant attitude offset needs no allowance: it turns the whole estimate.

A target that touches another object is one object with it. The shape has to be
the real one: `shapeError` allows for millimetres, not for a missing array.
