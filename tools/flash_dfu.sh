#!/usr/bin/env bash
# OPTION B (no ST-LINK): write the PX4 bootloader into the H743 through the ST ROM USB DFU loader.
#
# Enter ROM DFU: USB-C plugged in, HOLD BOOT0 (B902, bottom side, under the RESET button),
# press and release RESET (B901, top side), then release BOOT0. `lsusb` must show 0483:df11.
# Needs dfu-util: in a real terminal run  sudo apt install dfu-util  (not installed as of 2026-12-18).
# NOT verified on this board: whether the ROM loader's USB works with the 16 MHz CMOS oscillator
# (ST staff say the H7 DFU uses HSI48; hardware checklist P4-005 is still NOT_VERIFIED).
# If DFU does not enumerate, use the ST-LINK path: tools/swd.sh h7 flash-bl
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
BL="$REPO/firmware/kmutnb_ao-horizon_bootloader.bin"
command -v dfu-util >/dev/null || { echo "dfu-util missing: run 'sudo apt install dfu-util' in a real terminal"; exit 1; }
lsusb | grep -qi '0483:df11' || { echo "no ST DFU device (0483:df11): hold BOOT0, tap RESET, release BOOT0, retry"; exit 1; }
dfu-util -l | grep -i 'Internal Flash' || true
# erase only what is written (mass-erase needs the option bytes unlocked); :leave starts the bootloader
dfu-util -a 0 -d 0483:df11 --dfuse-address 0x08000000:leave -D "$BL"
echo "== done. The board should now enumerate as 'PX4 BL AO-Horizon' (3185:0038). Next: tools/upload_usb.sh"
