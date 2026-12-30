# bsk-modules

Modules that extend [Basilisk](https://avslab.github.io/basilisk/), built outside it into one
wheel. Installing the wheel adds them to a stock Basilisk of the same version.

| Module | What it is |
|---|---|
| [`lidar`](modules/lidar/README.md) | A flash lidar that measures the scene a scryer renderer holds |

## Build and test

```sh
pip install "bsk[all]==2.13.0" "bsk-sdk==2.13.0" "swig==4.5.1" scikit-build-core build pytest pillow
python -m build --wheel --no-isolation
pip install dist/*.whl
SCRYER=../scryer/target/release/scryer SCRYER_ASSETS=../scryer/assets python -m pytest
```

## Add a module

1. Make `modules/<name>/` with `<name>.h`, `<name>.cpp` and `<name>.i`.
2. Put any new message in `modules/<name>/messages/<Name>MsgPayload.h`. Message names are shared
   by all modules.
3. Add `add_basilisk_module(<name>)` to `CMakeLists.txt`, with `LINK_LIBS` for its libraries.
4. Put its tests in `modules/<name>/tests/` and a line in the table above.

It is then `from bsk_modules import <name>`.
