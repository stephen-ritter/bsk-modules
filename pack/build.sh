#!/usr/bin/env bash
# Pin and zip the pack around one wheel. WHEEL names a built wheel; without it the wheel is
# built inside orrery's firmware image, whose Python and C library match its world's.
# ORRERY names an orrery checkout and PYTHON a Python that runs its pack tool.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE="${IMAGE:-orrery-firmware:dev}"
WHEEL="${WHEEL:+$(realpath "$WHEEL")}"
ORRERY="$(cd "${ORRERY:-$HERE/../../orrery}" && pwd)"
PYTHON="${PYTHON:-$ORRERY/.venv/bin/python}"

rm -rf "$HERE/world" && mkdir -p "$HERE/world"
if [ -n "$WHEEL" ]; then
    cp "$WHEEL" "$HERE/world/"
else
    echo "==> building the wheel in $IMAGE"
    docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -w /tmp \
        -v "$HERE/..:/src:ro" -v "$HERE/world:/out" "$IMAGE" bash -c '
        set -euo pipefail
        python3 -m venv /tmp/venv
        /tmp/venv/bin/pip install -q build
        mkdir /tmp/ext && cd /src
        cp -r CMakeLists.txt pyproject.toml README.md LICENSE licenses modules src /tmp/ext/
        /tmp/venv/bin/python -m build --wheel --outdir /out /tmp/ext
    '
fi

echo "==> checking that the wheel needs only libraries the world image has"
unpacked="$(mktemp -d)"
trap 'rm -rf "$unpacked"' EXIT
python3 -m zipfile -e "$HERE"/world/*.whl "$unpacked"
needed="$(find "$unpacked" -name "*.so" -exec readelf -d {} + | sed -n "s/.*NEEDED.*\[\(.*\)\]/\1/p" | sort -u)"
echo "$needed"
extra="$(echo "$needed" | grep -vE "^(libc|libm|libstdc\+\+|libgcc_s|ld-linux-x86-64)\.so" || true)"
[ -z "$extra" ] || { echo "the wheel needs $extra"; exit 1; }

cd "$ORRERY"
"$PYTHON" -m packs pin "$HERE"
"$PYTHON" -m packs check "$HERE"
"$PYTHON" -m packs zip "$HERE" -o "$HERE/bsk-modules.zip"
