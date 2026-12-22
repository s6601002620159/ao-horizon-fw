# ao_horizon_fw: PX4 firmware for the AO-Horizon Rev A flight controller

AO-Horizon (AeroOptix-Horizon) Rev A = STM32H743VIT6 FMU + STM32F100C8T6B px4io, a Pixhawk-6C-class board
designed by the KMUTNB team (hardware repo: AeroOptix-Horizon @2c7ed02, 2026-12-05).

| Start here | |
|---|---|
| Repair sheet + sensor test for the technician (Thai) | [`docs/TECHNICIAN_TH.md`](docs/TECHNICIAN_TH.md) |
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
tools/mavsh.py                 NSH commands over MAVLink on USB (PX4 running); needs only pymavlink + pyserial
tools/sensor_test.py           acceptance test of the five on-board sensors: verdict per part, --diagnose, --watch
tools/fake_board.py            simulated AO-Horizon (real MAVLink + NSH framing) for tests without hardware
tools/e2e_sim.py               runs the sensor test's command line against fake_board.py, all modes
tools/bitbang_probe.py         wire-level probe of the sensor buses through `gpio` in NSH (I2C/SPI bit-bang)
tools/board_scan.py            every usable H743 pin: stuck levels and bridges between neighbours
tools/net_continuity.py        copper continuity of every net in a kicad_pcb (no KiCad needed)
tools/board_map.py             draws docs/board_map.png from the kicad_pcb
tools/pcb_pads.py              kicad_pcb -> ref/aoh_revA_pads.json (pad -> net)
ref/                           netlist extract + the hardware team's pin allocation / SW notes / renders
```

Build: `tools/build.sh all && python3 -I tools/check_pins.py`

Sensor test on any PC: `python -m pip install -r requirements.txt`, plug the board in, `python tools/sensor_test.py`.
No PX4 tree needed. Run on the real board from Linux. On Windows and macOS the workflow `selftest` runs every mode
against a simulated board (`tools/e2e_sim.py`); the USB serial driver of those systems is the one part not exercised.

## Licences

- `boards/` derives from PX4-Autopilot v1.16.2 board files (BSD 3-Clause; the file headers are kept). The images in
  `firmware/` are PX4 + NuttX builds (BSD 3-Clause, Apache 2.0).
- `ref/` holds files copied or extracted from the hardware repository AeroOptix-Horizon (CERN-OHL-S-2.0).
