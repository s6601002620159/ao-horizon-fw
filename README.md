# ao_horizon_fw: PX4 firmware for the AO-Horizon Rev A flight controller

AO-Horizon (AeroOptix-Horizon) Rev A = STM32H743VIT6 FMU + STM32F100C8T6B px4io, a Pixhawk-6C-class board
designed by the KMUTNB team (hardware repo: AeroOptix-Horizon @2c7ed02, 2026-12-05).

| Start here | |
|---|---|
| First flash / bring-up (Thai) | [`docs/BRINGUP_TH.md`](docs/BRINGUP_TH.md) |
| Where to connect | [`docs/board_map.png`](docs/board_map.png) |
| Why things are the way they are | [`docs/DECISIONS.md`](docs/DECISIONS.md) |

```
boards/kmutnb/ao-horizon/      FMU board port (bootloader + app), base px4/fmu-v6c, PX4 v1.16.2
boards/kmutnb/ao-horizon-io/   px4io for the F100 (io-v2 + HSE-bypass clock hook)
firmware/                      built images + BUILD_INFO.txt (md5, PX4 tree state)
tools/build.sh                 build all three images in ~/px4_y4 (PX4_TREE=... to change)
tools/check_pins.py            gate: firmware pins == Rev A netlist (ref/aoh_revA_pads.json); run before flashing
tools/swd.sh                   ST-LINK: probe (chip id + oscillator test), flash, clock check, erase
tools/upload_usb.sh            app over USB through the PX4 bootloader
tools/flash_dfu.sh             option B: H743 bootloader through the ST ROM DFU (BOOT0 button)
tools/nsh.py                   NSH over USB or the CN602 debug UART, bring-up command set, logs/
tools/board_map.py             draws docs/board_map.png from the kicad_pcb
tools/pcb_pads.py              kicad_pcb -> ref/aoh_revA_pads.json (pad -> net)
ref/                           netlist extract + the hardware team's pin allocation / SW notes / renders
```

Build: `tools/build.sh all && python3 -I tools/check_pins.py`
