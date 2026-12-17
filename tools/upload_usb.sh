#!/usr/bin/env bash
# Load the PX4 app over USB-C once the AO-Horizon PX4 bootloader is in flash.
#   tools/upload_usb.sh            uploads firmware/kmutnb_ao-horizon_default.px4
#   tools/upload_usb.sh other.px4
# The uploader waits for the board: plug USB-C in (or press RESET B901) after starting it.
# It refuses images whose board_id is not 9710 (AO-Horizon); never pass --force with a stock image.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
PX4="${PX4_TREE:-$HOME/px4_y4}"
IMG="${1:-$REPO/firmware/kmutnb_ao-horizon_default.px4}"
[ -f "$IMG" ] || { echo "missing $IMG (run tools/build.sh all)"; exit 1; }
python3 -c "import json,zlib,base64,sys; d=json.load(open('$IMG')); print('== image board_id', d['board_id'], '| image_size', d['image_size'], '| git', d.get('git_identity','?')); sys.exit(d['board_id']!=9710)" \
  || { echo "!! not an AO-Horizon image (board_id must be 9710)"; exit 1; }
if systemctl is-active --quiet ModemManager 2>/dev/null; then
  echo "!! ModemManager is running and may grab /dev/ttyACM0. In a real terminal: sudo systemctl stop ModemManager"
fi
echo "== waiting for the AO-Horizon bootloader on USB (plug in USB-C or press RESET now)"
exec python3 "$PX4/Tools/px_uploader.py" --port "/dev/serial/by-id/usb-KMUTNB_PX4_BL_AO-Horizon*,/dev/serial/by-id/*PX4*,/dev/ttyACM*" "$IMG"
