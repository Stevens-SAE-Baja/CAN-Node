#!/usr/bin/env bash
# Fetch the Morse Micro MM-IoT-SDK (morselib host stack, prebuilt libmorse.a, MM6108 firmware + BCFs, example shims)
# into third_party/mm-iot-sdk (not committed: the prebuilt library and firmware are under Morse Micro's own licenses;
# the SDK shims we adapt in ecu_platform/Core/Src/mmport are Apache-2.0).
set -euo pipefail

REPO_URL="https://github.com/MorseMicro/mm-iot-sdk.git"
TAG="2.14.3"
DEST="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/third_party/mm-iot-sdk"

if [ ! -d "$DEST/.git" ]; then
    git clone --depth 1 --branch "$TAG" "$REPO_URL" "$DEST"
fi
if [ "$(git -C "$DEST" describe --tags --exact-match 2>/dev/null || true)" != "$TAG" ]; then
    git -C "$DEST" fetch --depth 1 origin "refs/tags/$TAG:refs/tags/$TAG"
    git -C "$DEST" checkout --quiet "$TAG"
fi
echo "mm-iot-sdk at $(git -C "$DEST" describe --tags --exact-match) ($(git -C "$DEST" rev-parse --short HEAD))"
