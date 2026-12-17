#!/usr/bin/env bash
# SWD helper for AO-Horizon Rev A: ST-LINK (V2, V2 clone or V3) + openocd 0.12.
#
#   tools/swd.sh h7 probe       read the chip ID, test the 16 MHz oscillator (HSE bypass); writes nothing to flash
#   tools/swd.sh h7 flash-bl    write the PX4 bootloader at 0x08000000 (then load the app over USB)
#   tools/swd.sh h7 flash-all   write bootloader + app in one go (when USB uploading does not work)
#   tools/swd.sh h7 clock       while firmware runs: halt, report the clock source, resume
#   tools/swd.sh h7 erase       mass erase (recovery)
#   tools/swd.sh io ...         the same for the STM32F100 px4io (test pads TP601-TP606)
#                               io flash-all = IO bootloader + AO-Horizon px4io firmware
#
# Wiring: docs/BRINGUP_TH.md. H743 = CN602 (bottom side). F100 = TP603 SWDIO, TP604 SWCLK, TP606 GND.
# No NRST line on CN602, so resets are software resets (SYSRESETREQ): reset_config none.
# Slow SWD for long or soldered wires: SWD_KHZ=200 tools/swd.sh ...
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
FW="$REPO/firmware"
chip="${1:-}"; cmd="${2:-}"
KHZ="${SWD_KHZ:-480}"

case "$chip" in
  h7) TGT=target/stm32h7x_dual_bank.cfg; RCC_CR=0x58024400; RCC_CFGR=0x58024410; IDC=0x5C001000
      WANT_DEV=0x450; NAME="STM32H743 (FMU)"; FSIZE=0x1FF1E880; SWS_SHIFT=3; SWS_MASK=7; SWS_NAMES="HSI CSI HSE PLL1"
      CLOCK_WANT="want PLL1 with HSEBYP=1 HSERDY=1 (480 MHz from the 16 MHz oscillator)"
      BL="$FW/kmutnb_ao-horizon_bootloader.bin"; ALL="$FW/kmutnb_ao-horizon_combined_bl+app.bin" ;;
  io) TGT=target/stm32f1x.cfg; RCC_CR=0x40021000; RCC_CFGR=0x40021004; IDC=0xE0042000
      WANT_DEV=0x420; NAME="STM32F100 (px4io)"; FSIZE=0x1FFFF7E0; SWS_SHIFT=2; SWS_MASK=3; SWS_NAMES="HSI HSE PLL ?"
      CLOCK_WANT="want HSE with HSEBYP=1 (24 MHz oscillator). PLL = fallback from HSI: U302 did not start"
      BL="$FW/px4_io-v2_bootloader.bin"; ALL="$FW/kmutnb_ao-horizon-io_combined_bl+app.bin" ;;
  *) sed -n '2,15p' "$0"; exit 2 ;;
esac

ocd() {  # run openocd with the given TCL, exit with openocd's status
  if [ -n "${SWD_PRINT_TCL:-}" ]; then printf '%s\n' "$1"; return 0; fi
  openocd -f interface/stlink.cfg -f "$TGT" -c "adapter speed $KHZ" -c "reset_config none" \
          -c "init" -c "$1" -c "shutdown" 2>&1 | sed -e '/^Info : \(Listening\|clock speed\|STLINK V\|Target voltage\)/!{/^Info :/d}'
  return "${PIPESTATUS[0]}"
}

TCL_ID="
reset halt
set idc [read_memory $IDC 32 1]
set dev [expr {\$idc & 0xfff}]
echo [format {== $NAME: DBGMCU_IDCODE 0x%08x  DEV_ID 0x%03x  REV_ID 0x%04x} \$idc \$dev [expr {\$idc >> 16}]]
if {\$dev != $WANT_DEV} { echo {!! unexpected DEV_ID (want $WANT_DEV): wrong chip or wrong wiring}; shutdown error }
"

case "$cmd" in
  probe)
    # After 'reset halt' the core is stopped at the reset vector: RCC is in its reset state
    # (SYSCLK = HSI, HSEON = 0), so HSEBYP may be written. HSERDY only sets once the HSE
    # start-up counter has counted the oscillator's edges, so it proves a clock is on OSC_IN.
    ocd "$TCL_ID
set cr [read_memory $RCC_CR 32 1]
echo [format {   RCC_CR after reset 0x%08x} \$cr]
write_memory $RCC_CR 32 [expr {\$cr | 0x40000}]
write_memory $RCC_CR 32 [expr {\$cr | 0x50000}]
sleep 20
set cr2 [read_memory $RCC_CR 32 1]
set hse_bad [expr {(\$cr2 & 0x20000) == 0}]
if {\$cr2 & 0x20000} { echo [format {== HSE bypass: READY (RCC_CR 0x%08x) -> oscillator runs, firmware clock setup will work} \$cr2] } else { echo [format {!! HSE bypass: NOT READY (RCC_CR 0x%08x) -> no clock on OSC_IN: check the oscillator, its 3V3 supply and enable pin before flashing} \$cr2] }
reset halt
set cr [read_memory $RCC_CR 32 1]
write_memory $RCC_CR 32 [expr {\$cr | 0x10000}]
sleep 20
set cr3 [read_memory $RCC_CR 32 1]
if {\$cr3 & 0x20000} { echo {   (info only, not a pass/fail) HSE also starts in crystal mode: a hint for the ROM-DFU option, not a proof} } else { echo {   (info only, not a pass/fail) HSE does not start in crystal mode: the ROM-DFU option may have to run without it} }
reset halt
set f [read_memory $FSIZE 16 1]
echo [format {   flash size register: %d KB} \$f]
reset run
echo {   (target reset and left running)}
if {\$hse_bad} { shutdown error }
"
    ;;
  clock)
    ocd "halt
set cr [read_memory $RCC_CR 32 1]
set cfgr [read_memory $RCC_CFGR 32 1]
set sws [expr {(\$cfgr >> $SWS_SHIFT) & $SWS_MASK}]
set names {$SWS_NAMES}
echo [format {== SYSCLK source: %s   (RCC_CR 0x%08x, RCC_CFGR 0x%08x, HSEBYP=%d HSERDY=%d)} [lindex \$names \$sws] \$cr \$cfgr [expr {(\$cr>>18)&1}] [expr {(\$cr>>17)&1}]]
echo {   $CLOCK_WANT}
resume
"
    ;;
  flash-bl|flash-all)
    img="$BL"; [ "$cmd" = flash-all ] && img="$ALL"
    [ -f "$img" ] || { echo "missing $img (run tools/build.sh all)"; exit 1; }
    echo "== writing $(basename "$img") ($(stat -c %s "$img") bytes) to $NAME at 0x08000000" >&2
    ocd "$TCL_ID
program {$img} 0x08000000 verify
reset run
"
    ;;
  erase)
    if [ "$chip" = h7 ]; then
      ocd "$TCL_ID
stm32h7x mass_erase 0
stm32h7x mass_erase 1
echo {== H743 mass erase done (both banks)}"
    else
      ocd "$TCL_ID
stm32f1x mass_erase 0
echo {== F100 mass erase done}"
    fi
    ;;
  *) sed -n '2,15p' "$0"; exit 2 ;;
esac
