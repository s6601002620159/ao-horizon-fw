#!/usr/bin/env bash
# OPTION B (no ST-LINK): write the PX4 bootloader into the H743 through the ST ROM USB DFU loader.
#
# Enter ROM DFU: USB-C plugged in, HOLD BOOT0 (B902, bottom side, under the RESET button),
# press and release RESET (B901, top side), then release BOOT0. `lsusb` must show 0483:df11.
# Needs dfu-util: in a real terminal run  sudo apt install dfu-util  (not installed as of 2026-12-18).
# Verified on Rev A 2026-12-22: the ROM loader enumerates (0483:df11, "DFU in FS Mode") with the
# CMOS oscillator fitted (P4-005), and this script's bootloader then came up as 3185:0038.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
BL="$REPO/firmware/kmutnb_ao-horizon_bootloader.bin"
command -v dfu-util >/dev/null || { echo "dfu-util missing: run 'sudo apt install dfu-util' in a real terminal"; exit 1; }
lsusb | grep -qi '0483:df11' || { echo "no ST DFU device (0483:df11): hold BOOT0, tap RESET, release BOOT0, retry"; exit 1; }
dfu-util -l | grep -i 'Internal Flash' || true
# erase only what is written (mass-erase needs the option bytes unlocked); :leave starts the bootloader
# dfu-util exits 74 ("Error during download get_status") after :leave on the H7 ROM loader even when
# the write succeeded (seen 2026-12-22): judge by what enumerates afterwards, not by the exit code.
rc=0; dfu-util -a 0 -d 0483:df11 --dfuse-address 0x08000000:leave -D "$BL" || rc=$?
for _ in 1 2 3 4 5 6 7 8; do lsusb | grep -qi '3185:0038' && break; sleep 1; done
if lsusb | grep -qi '3185:0038'; then
  echo "== done (dfu-util rc=$rc): 'PX4 BL AO-Horizon' (3185:0038) is on USB -> the 16 MHz HSE runs. Next: tools/upload_usb.sh"
else
  echo "!! dfu-util rc=$rc and no 3185:0038 on USB: suspect the 16 MHz oscillator (U202) first; re-enter DFU with BOOT0 to retry"
  exit 1
fi
