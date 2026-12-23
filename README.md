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
tools/sensor_bench.py          window (GTK 3): set zero in QGroundControl's order, test one sensor type at a time -> results.csv + PNG
tools/sensor_link.py           what the window runs on: calibration commands, readings per chip, statistics, files; has its own command line
tools/fake_board.py            simulated AO-Horizon (real MAVLink + NSH framing, streams, calibrations) for tests without hardware
tools/e2e_sim.py               runs the sensor test's and the bench's command lines against fake_board.py, all modes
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

Sensor bench (Linux desktop): `python3 tools/sensor_bench.py --out <folder>`, or `--demo` to try it on the simulated
board. One page per sensor type in QGroundControl's order (Compass, Gyroscope, Accelerometer, Level Horizon, Airspeed),
then Barometer and the external sensors (GPS, rangefinder, power module; an external compass shows up on the Compass
page): live readings per chip, **Set zero** (the PX4 calibration QGC runs; it writes `CAL_*` / `SENS_BOARD_*_OFF` /
`SENS_DPRES_OFF` to the board after saving the old values to a file) and **Test** (N seconds -> mean, sigma, error against
the real value you type in). Every test adds rows to `results.csv` and one figure to `plots/`. The compass, gyro, accel
and level pages draw the board in 3-D as the sensors say it lies (solid = gravity or EKF2, dashed = the other one), with
PX4's name for the pose. Airspeed (MS4525DO), rangefinder (TF-Luna) and an INA226-type power module (0x41; the board
default is the INA228 driver) have their drivers off by default: their pages offer a button that sets the parameters and
reboots. The page "ตรวจ port ภายนอก" shows what answers on the external ports whether a driver runs or not (I2C scan of
the GPS, AIR and power ports, GPS UART status). Needs python3-gi (GTK 3) and matplotlib.
The same without a window: `python3 tools/sensor_link.py status | ports | cal <type> | test <type> | turn | enable <type>`.

## Licences

- `boards/` derives from PX4-Autopilot v1.16.2 board files (BSD 3-Clause; the file headers are kept). The images in
  `firmware/` are PX4 + NuttX builds (BSD 3-Clause, Apache 2.0).
- `ref/` holds files copied or extracted from the hardware repository AeroOptix-Horizon (CERN-OHL-S-2.0).
