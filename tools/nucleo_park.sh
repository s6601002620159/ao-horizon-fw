#!/usr/bin/env bash
# Use the STLINK-V3E on a NUCLEO-H753ZI (MB1364) as an SWD probe for the AO-Horizon F100 (px4io).
#
# Why this is needed: on MB1364 the STLINK-V3E SWD lines are hard-wired to the Nucleo's own H753
# (UM2407 Rev 6, Table 22 note 3: "PA13 and PA14 are shared with SWD signals connected to
# STLINK-V3E"); no solder bridge separates them, and ST does not support programming an external
# board this way. The Nucleo's H753 would answer on the same SWD bus as the F100.
#
# What this does: a RAM-only "park". With NOTHING wired to the Nucleo yet, it connects to the
# Nucleo's own H753 and switches PA13/PA14 from SWD to plain inputs. Its SWD port then stops
# answering. Nothing is written to the Nucleo's flash, so its PX4 bench image is kept; a reset or
# a power cycle of the Nucleo undoes the park.
#
#   tools/nucleo_park.sh park     park the Nucleo's H753, then check that it no longer answers
#   tools/nucleo_park.sh check    only check (the Nucleo's H753 must NOT answer)
#
# Before running: Nucleo USB plugged in, JP3 (T_NRST) REMOVED (any reset brings SWD back),
# nothing wired to CN11. After "PARKED": keep the Nucleo powered, wire GND first:
#   CN11 pin 8/19/20 GND -> TP606,  CN11 pin 13 (PA13 = SWDIO) -> TP603,  CN11 pin 15 (PA14 = SWCLK) -> TP604
# then: tools/swd.sh io probe   (it must read DEV_ID 0x420; 0x450 means the Nucleo's H753 is back)
# Use this rig for the F100 ONLY. The H743 shares DEV_ID 0x450 with the Nucleo, so swd.sh cannot
# tell them apart: flash the H743 over USB DFU instead (tools/flash_dfu.sh).
# When done: unplug the Nucleo's USB (undoes the park) and put JP3 back.
set -euo pipefail
cmd="${1:-}"

ocd() {  # openocd against the Nucleo's own H753; no reset, the running firmware keeps running
  if [ -n "${SWD_PRINT_TCL:-}" ]; then printf '%s\n' "$1"; return 0; fi
  openocd -f interface/stlink.cfg -f target/stm32h7x.cfg -c "adapter speed 480" -c "reset_config none" \
          -c "gdb_port disabled" -c "tcl_port disabled" -c "telnet_port disabled" \
          -c "init" -c "$1" -c "shutdown" 2>&1
}

check() {  # PASS only when the ST-LINK is found and the target does not answer
  [ -n "${SWD_PRINT_TCL:-}" ] && { echo "(check: openocd init, expect 'unable to connect to the target')"; return 0; }
  local out; out="$(ocd 'echo {target answered}' || true)"
  if printf '%s' "$out" | /usr/bin/grep -q 'STLINK V' && printf '%s' "$out" | /usr/bin/grep -q -i 'unable to connect to the target'; then
    echo "== PARKED: ST-LINK found, the Nucleo's H753 does not answer on SWD -> wire the F100 now (GND first)"
    return 0
  fi
  echo "$out" | tail -15
  if printf '%s' "$out" | /usr/bin/grep -q 'target answered'; then
    echo "!! NOT parked: the Nucleo's H753 still answers. Do not wire anything to the F100."
  else
    echo "!! check inconclusive: no ST-LINK, no USB permission, or another error (see the log above)"
  fi
  return 1
}

case "$cmd" in
  park)
    # Guards: DEV_ID 0x450 (H743/H753) and a non-blank flash word at 0x08000000. The AO-Horizon
    # H743 has never been flashed (0xFFFFFFFF), the Nucleo carries the PX4 bench image.
    out="$(ocd "
set idc [read_memory 0x5C001000 32 1]
set dev [expr {\$idc & 0xfff}]
set w0 [read_memory 0x08000000 32 1]
echo [format {== target: DBGMCU_IDCODE 0x%08x DEV_ID 0x%03x, flash word0 0x%08x} \$idc \$dev \$w0]
if {\$dev != 0x450} { echo {!! not an H7 (want DEV_ID 0x450): is this the Nucleo?}; shutdown error
} elseif {\$w0 == 0xffffffff} { echo {!! blank flash: this looks like the AO-Horizon H743, not the Nucleo. Unwire it.}; shutdown error
} else {
  echo {== parking: GPIOA clock on, PA13/PA14 -> input (the SWD link drops now; errors after this line are expected)}
  mmw 0x580244E0 0x1 0x0
  mmw 0x58020000 0x0 0x3C000000
}
" || true)"
    [ -n "${SWD_PRINT_TCL:-}" ] && { printf '%s\n' "$out"; check; exit 0; }
    printf '%s\n' "$out" | /usr/bin/grep -E '^==|^!!|STLINK V|Target voltage|Error: (open failed|init mode)' || true
    if ! printf '%s' "$out" | /usr/bin/grep -q '^== parking:'; then
      printf '%s\n' "$out" | tail -8
      echo "!! park aborted before any write (no ST-LINK, no USB permission, no target, or a guard tripped)"; exit 1
    fi
    sleep 1
    check
    ;;
  check) check ;;
  *) sed -n '2,25p' "$0"; exit 2 ;;
esac
