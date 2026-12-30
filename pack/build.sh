#!/usr/bin/env bash
# Build the wheel inside orrery's firmware image, whose Python and C library match its world's,
# then pin and zip the pack. ORRERY names an orrery checkout with its Python environment.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE="${IMAGE:-orrery-firmware:dev}"
ORRERY="$(cd "${ORRERY:-$HERE/../../orrery}" && pwd)"
PYTHON="${PYTHON:-$ORRERY/.venv/bin/python}"

rm -rf "$HERE/world" && mkdir -p "$HERE/world"
echo "==> building the wheel in $IMAGE"
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -w /tmp \
    -v "$HERE/..:/src:ro" -v "$HERE/world:/out" "$IMAGE" bash -c '
    set -euo pipefail
    python3 -m venv /tmp/venv
    /tmp/venv/bin/pip install -q build
    mkdir /tmp/ext && cd /src && cp -r CMakeLists.txt pyproject.toml README.md modules src /tmp/ext/
    /tmp/venv/bin/python -m build --wheel --outdir /out /tmp/ext

    echo "==> checking that the wheel needs only libraries the world image has"
    mkdir /tmp/wheel && python3 -m zipfile -e /out/*.whl /tmp/wheel
    needed="$(find /tmp/wheel -name "*.so" -exec readelf -d {} + | sed -n "s/.*NEEDED.*\[\(.*\)\]/\1/p" | sort -u)"
    echo "$needed"
    extra="$(echo "$needed" | grep -vE "^(libc|libm|libstdc\+\+|libgcc_s|ld-linux-x86-64)\.so" || true)"
    [ -z "$extra" ] || { echo "the wheel needs $extra"; exit 1; }
'
cd "$ORRERY"
"$PYTHON" -m packs pin "$HERE"
"$PYTHON" -m packs check "$HERE"
"$PYTHON" -m packs zip "$HERE" -o "$HERE/bsk-modules.zip"
