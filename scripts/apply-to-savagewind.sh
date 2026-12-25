#!/usr/bin/env bash
set -euo pipefail

# Apply savagewind-dualsense into a SavageWindRecomp checkout (base commit 8ddd0b76).
# Usage: ./scripts/apply-to-savagewind.sh /path/to/SavageWindRecomp

if [ $# -ne 1 ]; then
    echo "Usage: $0 <path-to-SavageWindRecomp>" >&2
    exit 1
fi

SW_DIR="$1"
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
PATCH="$REPO_DIR/patches/savagewind-8ddd0b76-integration.patch"

if [ ! -f "$SW_DIR/Makefile" ]; then
    echo "Error: $SW_DIR does not look like a SavageWindRecomp checkout." >&2
    exit 1
fi

if [ ! -d "$SW_DIR/third_party/savagewind-dualsense" ]; then
    echo "Adding third_party/savagewind-dualsense submodule..."
    git -C "$SW_DIR" submodule add https://github.com/ddd-ms/savagewind-dualsense.git third_party/savagewind-dualsense
fi

echo "Applying Savage Wind runtime integration patch..."
git -C "$SW_DIR" apply --check "$PATCH"
git -C "$SW_DIR" apply "$PATCH"

echo "Done. Build & test with:"
echo "  make -j16 RELEASE=1 build/savagewind.exe build/gamelib-id.txt"
echo "  make test-dualsense-immersion test-dualsense-fx"
