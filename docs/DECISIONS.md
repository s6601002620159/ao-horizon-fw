# AO-Horizon firmware: decisions made 2026-12-18 (owner asleep; review these)

Each line says what I chose, why, and how to change it. ✅ = checked by a tool or by reading the code;
⚠️ = assumed, must be confirmed on the bench or by the owner.

| # | Decision | Why | To change |
|---|---|---|---|
| D1 | Board target `kmutnb/ao-horizon` (+ `kmutnb/ao-horizon-io`), built in `~/px4_y4` (PX4 v1.16.2), base = `px4/fmu-v6c` | Answers clock-note Q1. Same PX4 version as the thesis tree; v6c is the closest board (H743 + F100 IO, ICM-45686). | `PX4_TREE=<tree> tools/build.sh all` |
| D2 | The app is built from `~/px4_y4` **with its local thesis patches** (25 tracked files: tiltrotor, weathervane, TECS, MC/FW rate + position control, logger), `default` label (no `lqi_control`, which does not build for NuttX) | This tree is what the thesis flies. For the bench bring-up those modules are idle. The exact diff ships as `firmware/px4_tree_local.diff`, with its hash in `BUILD_INFO.txt`. | If anything behaves oddly, A/B against a clean v1.16.2 checkout |
| D3 | `BOARD_TYPE` 9710 (new id) | Stock fmu-v6c images (id 56) are refused by our bootloader, and ours by a v6c board, so no wrong-pinout image can be loaded by accident. | `hw_config.h` + `firmware.prototype` |
| D4 | USB VID/PID 3185:0038 kept (= fmu-v6c), strings "KMUTNB" / "PX4 AO-Horizon" / "PX4 BL AO-Horizon" | QGC and px_uploader find the board without changes. The board id (D3) still stops a wrong image. | `nuttx-config/*/defconfig` CDCACM_* |
| D5 | H743 clock: HSE in **bypass** (`STM32_HSEBYP_ENABLE`), 16 MHz → 480 MHz, PLLs as v6c ✅ (`orr #0x50000` to RCC_CR found in both the bootloader and app ELF) | U202 is a CMOS oscillator (hardware DEC-044/045). | `board.h` |
| D6 | F100 clock: board hook `stm32_board_clockconfig()` with HSEBYP, SYSCLK = HSE 24 MHz like stock io-v2 ✅. **Added**: if the HSE never becomes ready, run 24 MHz from HSI/2×6 PLL instead | Answers clock-note Q2 with option (a), no NuttX patch. The fallback keeps the 1.5 Mb/s FMU link and PWM timing nominal if U302 fails. `tools/swd.sh io clock` reports which source is in use. | `ao-horizon-io/src/clockconfig.c` (delete the fallback block to get stock behaviour) |
| D7 | F100 IO bootloader = the **stock prebuilt** `px4_io-v2_bootloader.bin`; our px4io keeps io-v2 `board_id` 10 | Disassembly shows it only enables HSI (`rcc_osc_on(4)`), so it does not care about the oscillator ✅. Keeping id 10 means the stock IO bootloader and the FMU's `px4io update` both accept our image. | n/a |
| D8 | Custom px4io ships inside the FMU ROMFS as `/etc/extras/px4_io-v2_default.bin` | `rcS` hard-codes that name; the FMU then flashes the right image itself whenever the CRC differs ✅ (md5 match checked). | `tools/build.sh io` |
| D9 | Parameters in internal flash sector 15 (0x081E0000, 128 KB); bootloader erases sectors 1–14 only; app limit 1792 KB (now 1.64 MB = **89 %**) | No FRAM on the board, and the SD card is optional. ⚠️ 11 % headroom: adding modules may overflow; drop unused ones from `default.px4board` first. | `hw_config.h`, `init.c`, `script.ld` |
| D10 | Serial: TEL1 = UART7 `ttyS4` (SiK, MAVLink 57600), TEL2 = USART1 `ttyS0` (companion), GPS1 = USART2 `ttyS1`, TEL3 = UART8 `ttyS5` (TF-Luna later, off), console = USART3 57600 on CN602, px4io = USART6 1.5 Mb/s; no flow control | Pin allocation rev 0.35 + SW-7. Port numbers follow NuttX order with reordering disabled ✅. | `default.px4board`, `board_config.h` |
| D11 | Outputs: MAIN1–8 via px4io (MAIN1–4 motors, MAIN5–8 surfaces; PWM, no DShot); AUX1–4 = H743 TIM5 (tilts) at **50 Hz** default | DEC-050. 50 Hz is safe for any analog servo until the tilt servo is chosen (P2-005). | `PWM_AUX_TIM0` |
| D12 | Sensors: ICM-45686 ×2 (SPI1, SPI4), ICP-20100 0x63 + BMP581 0x46 + IST8310 0x0C on internal I2C2, external compass on I2C1 (GPS), INA228 PM02D on I2C4 (`SENS_EN_INA228` 1) | Netlist straps checked by `check_pins.py` ✅; INA228 per team answer Q14. ⚠️ If the PM is the INA226 type, swap the two params. | `rc.board_sensors`, `rc.board_defaults` |
| D13 | ⚠️ Rotations all `-R 0` (both IMUs, IST8310) | IMU: footprint at 90° with pin 1 bottom-left → chip +X forward, +Y left, which is the driver's frame (datasheet axes from memory, not re-read). IST8310: not checked. | Bench test, BRINGUP step 5 |
| D14 | Main RGB LED: red = CPU overload, blue = arm state (10 Hz not ready / 1 Hz ready), green = armed; bootloader: red blink = waiting, blue = USB activity. All active low ✅ | SW-1 roles. | `board_config.h` |
| D15 | px4io green LED made active low (stock io-v2 drives it active high) | D902 is common-anode on +3V3 (PA11 → R905 → cathode) ✅. Without this, "armed" would show the green LED off. | `ao-horizon-io/src/board_config.h` |
| D16 | Safety switch / safety LED: stock px4io behaviour on GPS1 pins 6/7 | Pixhawk standard. ⚠️ Without a GPS module with a button, outputs stay safety-locked; that is good on the bench. Decide later (`COM_PREARM_MODE`, `CBRK_IO_SAFETY`). | params |
| D17 | Removed from v6c: CAN/UAVCAN, IMU heater, ADC battery + `board_adc`, FRAM/MTD, DShot, BMI055/088, MS5611, ICM-42688P, manifest | Not on this board (DEC-107 etc.). | `default.px4board` |
| D18 | No airframe set (`SYS_AUTOSTART` 0) | Bring-up only checks sensors and IO. The real Model G airframe for this board is a separate step (the gz airframe 4600 is SITL-only). | QGC Airframe |
| D20 | px4io keeps the stock `ADC_RSSI` feature on PA5, which on this board is the +VSERVO2 rail sense | Only the RSSI field of RC coming through the IO is affected (RC is planned over ELRS MAVLink). Reading it as a rail voltage needs a px4io change (hardware P2-005). Reviewed in `check_pins.py` section 6. | px4iofirmware |
| D19 | First flash: H743 bootloader over SWD (CN602), app over USB; F100 IO bootloader + px4io together over SWD on the test pads | One path that also tests the oscillators before writing anything (`swd.sh probe`). DFU via B902 is option B (not verified with this oscillator, P4-005). | `docs/BRINGUP_TH.md` |

Open questions for the owner / hardware team:
1. Which SWD probe is available? (needed for the F100 in any case)
2. PM02D variant: INA228 (0x45) or INA226 (0x41)?
3. Tilt servo model → AUX PWM rate (50 Hz now).
4. Safety-switch policy for the real aircraft (keep the GPS button, or disable it by circuit breaker).
