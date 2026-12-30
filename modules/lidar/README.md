# Lidar

A flash lidar.
Each scan fires a grid of beams at one instant. A running scryer renderer says where each beam
first meets a surface of any vehicle in the scene, so one vehicle hides another as it does in a
camera image, and the module makes of that what the instrument would report.

- `scanOutMsg`: beam angles, measured distances and return strengths. Nothing else, so
  flight software that reads it knows only what the instrument does.
- `truthOutMsg`: true distance, surface angle and vehicle per beam, for tests.

```python
from bsk_modules import lidar

scanner = lidar.Lidar()
scanner.endpoint = "tcp://localhost:5556"
scanner.carrier = "chaser"
for craft in spacecraft:
    scanner.addVehicle(craft.ModelTag, craft.scStateOutMsg)
sim.AddModelToTask("tick", scanner)  # after vizInterface
```

In an orrery scenario, looking along the carrier's +z axis as a `[[camera]]` does by default.
orrery sets `endpoint`, `carrier` and the vehicles itself:

```toml
[[spacecraft.modules]]
module = "bsk_modules.lidar.Lidar"
name = "lidar"

[spacecraft.modules.settings]
sigma_SB = [0.0, -0.41421356237, 0.0]
r_SB_B = [0.0, 0.0, 0.8]
```

It is a Basilisk power node, so a battery can pay for it: `powerDraw` is what it draws while on
[W], reported in `nodePowerOutMsg`. `nodeStatusInMsg` turns it off and on. Off, it draws
nothing and takes no scan, and its first scan comes a period after it is turned on.

The carrier blocks no beam that starts within its bounding sphere.

The renderer learns what vehicles look like from `vizInterface`, which needs a camera
configured to send a scene. Where they are comes with each scan. The renderer needs scryer's
`SCAN` request, and no GPU for it.

Beams do not meet planets, a scan is one instant for all its beams, and every surface scatters
evenly: there is no return from a mirror or a retroreflector as such.

Its tests fly against a live scryer, named by `SCRYER` and `SCRYER_ASSETS`, and are skipped
without one.
