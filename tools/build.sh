#!/usr/bin/env bash
# Build the AO-Horizon firmware set inside the PX4 tree (default ~/px4_y4, PX4 v1.16.2).
#   tools/build.sh [bootloader|io|app|all]
# The board sources live in this repo (boards/kmutnb/...) and are rsynced into the
# PX4 tree first, so this repo stays the single source of truth.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
PX4="${PX4_TREE:-$HOME/px4_y4}"
WHAT="${1:-all}"
OUT="$REPO/firmware"
mkdir -p "$OUT" "$PX4/boards/kmutnb"

rsync -a --delete "$REPO/boards/kmutnb/ao-horizon/"    "$PX4/boards/kmutnb/ao-horizon/"
rsync -a --delete "$REPO/boards/kmutnb/ao-horizon-io/" "$PX4/boards/kmutnb/ao-horizon-io/"


cd "$PX4"
wipe_nuttx() {
  # NuttX builds in-source (platforms/nuttx/NuttX/{nuttx,apps}) and its make does
  # not always recompile after a config/target switch (lesson from the Nucleo port,
  # 2026-10-07). The three targets here use two chips (H743, F100), so wipe the
  # objects before every target. Costs ~1 min per build; correctness first.
  find "$PX4/platforms/nuttx/NuttX/nuttx" "$PX4/platforms/nuttx/NuttX/apps" \
       \( -name '*.o' -o -name '*.a' -o -name .depend -o -name Make.dep \) -delete
}
build() {  # $1 = make target
  local t="$1"
  wipe_nuttx
  rm -rf "build/$t"
  echo "== make $t"
  local t0=$(date +%s)
  make "$t" 2>&1 | tail -n 25
  echo "== $t done in $(( $(date +%s) - t0 )) s"
}

case "$WHAT" in
  bootloader|all)
    build kmutnb_ao-horizon_bootloader
    cp build/kmutnb_ao-horizon_bootloader/kmutnb_ao-horizon_bootloader.bin "$OUT/"
    cp build/kmutnb_ao-horizon_bootloader/kmutnb_ao-horizon_bootloader.elf "$OUT/"
    # ship it in extras too (PX4 convention; enables bl_update if ever turned on)
    cp "$OUT/kmutnb_ao-horizon_bootloader.bin" "$REPO/boards/kmutnb/ao-horizon/extras/"
    rsync -a "$REPO/boards/kmutnb/ao-horizon/extras/" "$PX4/boards/kmutnb/ao-horizon/extras/"
    ;;&
  io|all)
    build kmutnb_ao-horizon-io_default
    cp build/kmutnb_ao-horizon-io_default/kmutnb_ao-horizon-io_default.bin "$OUT/"
    cp build/kmutnb_ao-horizon-io_default/kmutnb_ao-horizon-io_default.elf "$OUT/"
    # rcS hard-codes /etc/extras/px4_io-v2_default.bin, so the custom (HSE bypass)
    # px4io image must carry that file name inside the FMU ROMFS.
    cp "$OUT/kmutnb_ao-horizon-io_default.bin" "$REPO/boards/kmutnb/ao-horizon/extras/px4_io-v2_default.bin"
    rsync -a "$REPO/boards/kmutnb/ao-horizon/extras/" "$PX4/boards/kmutnb/ao-horizon/extras/"
    # first SWD flash of the F100: stock PX4 IO bootloader (runs on HSI, 4 KB) + this px4io at 0x08001000
    cp "$PX4/boards/px4/io-v2/extras/px4_io-v2_bootloader.bin" "$OUT/"
    python3 - "$OUT" <<'PY'
import sys, os
out = sys.argv[1]
bl = open(os.path.join(out, 'px4_io-v2_bootloader.bin'), 'rb').read()
app = open(os.path.join(out, 'kmutnb_ao-horizon-io_default.bin'), 'rb').read()
assert len(bl) <= 0x1000 and 0x1000 + len(app) <= 64 * 1024, (len(bl), len(app))
open(os.path.join(out, 'kmutnb_ao-horizon-io_combined_bl+app.bin'), 'wb').write(bl + b'\xff' * (0x1000 - len(bl)) + app)
print('io combined', 0x1000 + len(app), 'bytes')
PY
    ;;&
  app|all)
    build kmutnb_ao-horizon_default
    for f in px4 bin elf; do cp "build/kmutnb_ao-horizon_default/kmutnb_ao-horizon_default.$f" "$OUT/"; done
    # combined image for a first flash over SWD/DFU: bootloader padded to 128K + app
    python3 - "$OUT" <<'PY'
import sys, os
out = sys.argv[1]
bl = open(os.path.join(out, 'kmutnb_ao-horizon_bootloader.bin'), 'rb').read()
app = open(os.path.join(out, 'kmutnb_ao-horizon_default.bin'), 'rb').read()
assert len(bl) <= 128 * 1024, len(bl)
img = bl + b'\xff' * (128 * 1024 - len(bl)) + app
open(os.path.join(out, 'kmutnb_ao-horizon_combined_bl+app.bin'), 'wb').write(img)
print('combined', len(img), 'bytes')
PY
    ;;
esac
ls -la "$OUT"
# provenance: which PX4 tree state produced these images
{
  echo "built $(date -Iseconds) on $(hostname) by tools/build.sh $WHAT"
  echo "PX4 tree $PX4 HEAD $(git -C "$PX4" rev-parse --short HEAD) ($(git -C "$PX4" describe --tags --always 2>/dev/null))"
  echo "PX4 tree local changes (tracked files): $(git -C "$PX4" status --short | grep -vc '^??') files, diff sha256 $(git -C "$PX4" diff | sha256sum | cut -c1-16)"
  echo "this repo $(git -C "$REPO" rev-parse --short HEAD 2>/dev/null)$(git -C "$REPO" diff --quiet -- boards 2>/dev/null || echo ' + uncommitted board changes')"
  echo
  (cd "$OUT" && md5sum *.bin *.px4 2>/dev/null)
} > "$OUT/BUILD_INFO.txt"
git -C "$PX4" diff > "$OUT/px4_tree_local.diff"
echo "== wrote $OUT/BUILD_INFO.txt"
