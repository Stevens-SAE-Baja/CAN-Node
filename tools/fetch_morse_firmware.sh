#!/usr/bin/env bash
# Fetch the Morse Micro MM6108 firmware + BCF binaries into third_party/morse-firmware (not committed:
# Morse Micro Binary Distribution License, may be used with Morse-chip hardware, distribute only unmodified).
set -euo pipefail

REPO_URL="https://github.com/MorseMicro/morse-firmware.git"
COMMIT="db4b69fd212990c59c5f1712e23060cbb94276ec"
DEST="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/third_party/morse-firmware"

if [ ! -d "$DEST/.git" ]; then
    git clone "$REPO_URL" "$DEST"
fi
if [ "$(git -C "$DEST" rev-parse HEAD)" != "$COMMIT" ]; then
    git -C "$DEST" cat-file -e "$COMMIT^{commit}" 2>/dev/null || git -C "$DEST" fetch origin
    git -C "$DEST" checkout --quiet "$COMMIT"
fi
echo "morse-firmware at $(git -C "$DEST" rev-parse HEAD)"
