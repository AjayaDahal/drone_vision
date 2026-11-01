#!/usr/bin/env bash
# Build mavlink-router (not packaged for Ubuntu 22.04) as a normal user, no sudo needed.
# setup_companion.sh installs the result.   Usage: deploy/build_mavlink_router.sh [source-dir]
set -euo pipefail
SRC="${1:-$HOME/mavlink-router}"
VERSION=v4
export PATH="$HOME/.local/bin:$PATH"
if ! command -v meson >/dev/null || ! command -v ninja >/dev/null; then
  python3 -m pip install --user meson ninja
fi
if [[ ! -d "$SRC" ]]; then
  git clone --branch "$VERSION" --depth 1 --recurse-submodules --shallow-submodules \
    https://github.com/mavlink-router/mavlink-router.git "$SRC"
fi
cd "$SRC"
[[ -f build/build.ninja ]] || meson setup build . --buildtype=release
ninja -C build
echo "built $SRC/build/src/mavlink-routerd ($("$SRC/build/src/mavlink-routerd" --version | head -1))"
