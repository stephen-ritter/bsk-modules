# bsk-modules

Modules that extend [Basilisk](https://avslab.github.io/basilisk/), built outside it into one
wheel. Installing the wheel adds them to a stock Basilisk of the same version.

| Module | What it is |
|---|---|
| [`lidar`](modules/lidar/README.md) | A flash lidar that measures the scene a scryer renderer holds |
| [`tracker`](modules/tracker/README.md) | Finds a vehicle of known shape in a lidar's scans and follows its position, velocity and attitude |

## Build and test

```sh
pip install "bsk[all]==2.13.0" "bsk-sdk==2.13.0" "swig==4.5.1" scikit-build-core build pytest pillow
python -m build --wheel --no-isolation
pip install dist/*.whl
SCRYER=../scryer/target/release/scryer SCRYER_ASSETS=../scryer/assets python -m pytest
```

## Fly it in orrery

Each [release](https://github.com/stephen-ritter/bsk-modules/releases) carries
`bsk-modules.zip`, an add-on pack. Install it once, then list it in a scenario:

```sh
python -m control packs install bsk-modules.zip
```

```toml
[addons]
packs = ["bsk-modules@0.5.0"]
```

[`examples/docking_lidar.toml`](examples/docking_lidar.toml) docks a chaser on what its lidar
sees. It needs bskforge 0.37.0 or later and the spacecraft models orrery's renderer holds:

```sh
python -m control run examples/docking_lidar.toml
```

To build the pack from this checkout, run `pack/build.sh`: it builds the wheel inside orrery's
firmware image and writes `pack/bsk-modules.zip`.

A new build is a new `version`, in `pack/pack.toml` and `pyproject.toml`. Pushing the tag
`v<version>` publishes it as a release.

## Add a module

1. Make `modules/<name>/` with `<name>.h`, `<name>.cpp` and `<name>.i`.
2. Put any new message in `modules/<name>/messages/<Name>MsgPayload.h`. Message names are shared
   by all modules.
3. Add `add_basilisk_module(<name>)` to `CMakeLists.txt`, with `LINK_LIBS` for its libraries.
4. If it looks at the rendered scene, list its class in `scene` in `pack/pack.toml`.
5. Put its tests in `modules/<name>/tests/` and a line in the table above.

It is then `from bsk_modules import <name>`.

## License

MIT — Stephen Ritter. See [`LICENSE`](LICENSE). The wheel also holds the code
[`licenses/`](licenses/README.md) lists.
