# AO-Horizon Rev A: flash firmware ครั้งแรก (bring-up)

สถานะ 2026-12-18: firmware ทั้ง 3 ตัว build ผ่าน, pin ทุกขาตรวจเทียบ netlist ของ Rev A ผ่าน (`tools/check_pins.py` 224/224 รวมการไล่ย้อนว่าไม่มีขาไหนที่ firmware ใช้แล้วไม่ได้ตรวจ)
**แต่ยังไม่เคยรันบนบอร์ดจริง** ทุกขั้นข้างล่างจึงมี "ต้องเห็นอะไร" กับ "ถ้าไม่เห็นทำอะไร" กำกับไว้

แผนที่จุดต่อ: [`docs/board_map.png`](board_map.png) (ตำแหน่งดึงจากไฟล์ PCB จริง)

```
ลำดับ:  0 ไฟเลี้ยง → 1 H743 bootloader → 2 PX4 app ผ่าน USB → 3 ดู console/NSH
        → 4 F100 (px4io) ผ่าน test pad → 5 เช็คทิศ sensor → (ทีหลัง) PM02D, GPS, servo, ESC
```

---

## ของที่ต้องเตรียม

| ของ | ใช้ทำอะไร | จำเป็น? |
|---|---|---|
| สาย USB-C (มีสาย data) | ไฟเลี้ยง + โหลด app + QGC | ต้องมี |
| มัลติมิเตอร์ | วัด rail | ต้องมี |
| USB-C power meter (ตัววัดกระแส) หรือ bench supply 5 V ตั้ง current limit | ดูกระแสตอนเสียบครั้งแรก | แนะนำมาก |
| **ST-LINK** (V2 ตัว clone ~150 บาทก็ได้, หรือ STLINK-V3MINIE) | SWD: F100 **ต้องใช้** (ไม่มีทางอื่น), H743 ใช้ได้หรือไปทาง DFU | ต้องมีสำหรับ F100 |
| สาย JST-SH 1.0 mm 6 pin ปลายเปลือย | ต่อ CN602 (ใต้บอร์ด) | ต้องมีถ้าใช้ ST-LINK กับ H743 |
| USB-UART **3.3 V** (CP2102/CH340/FT232) | ดู boot log ตั้งแต่บรรทัดแรก | ไม่จำเป็น (NSH ผ่าน USB-C ได้) |
| สายไฟเส้นเล็ก (30 AWG) + หัวแร้ง หรือ pogo pin | แตะ test pad ของ F100 (pad 1.5 mm) | ต้องมีสำหรับ F100 |
| microSD (FAT32) | log | ไม่จำเป็นตอน bring-up (param เก็บใน flash) |

- CN602 ใช้ pinout เดียวกับ **Pixhawk Debug Mini** (1 VREF, 2 TX, 3 RX, 4 SWDIO, 5 SWCLK, 6 GND) ดังนั้น
  Holybro "Pixhawk Debug Adapter" + STLINK-V3MINIE เสียบตรงได้ทั้ง SWD และ console ในสายเดียว
- ⚠️ ST-LINK บน NUCLEO-H753ZI (MB1364): UM2407 Rev 6 ตาราง 22 หมายเหตุ 3 บอกว่า PA13/PA14 ต่อตรงกับ SWD ของ STLINK-V3E แยกด้วย jumper ไม่ได้ และ ST ไม่รองรับการใช้ flash บอร์ดอื่น ทางอ้อม (ยังไม่พิสูจน์บนบอร์ดจริง): `tools/nucleo_park.sh park` สั่ง H753 บน Nucleo ให้ปล่อยขา SWD ชั่วคราวใน RAM (ไม่เขียน flash ของ Nucleo, ถอด USB = คืนสภาพ) ถอด JP3 ก่อน แล้วต่อ CN11 ขา 8/19 GND→TP606, ขา 13 SWDIO→TP603, ขา 15 SWCLK→TP604 **ใช้กับ F100 เท่านั้น** (H743 กับ H753 มี DEV_ID 0x450 เหมือนกัน swd.sh แยกไม่ออก H743 ให้ไปทาง DFU)
- Software บนเครื่องนี้: `openocd 0.12`, `stlink-tools` มีแล้ว, udev rule ของ ST-LINK มีแล้ว, ModemManager ปิดอยู่
  ยังไม่มี `dfu-util` (ใช้เฉพาะทาง B: `sudo apt install dfu-util` ใน terminal จริง)

## กฎตอน bring-up

- **เสียบ USB-C อย่างเดียว** ห้ามต่อแบต / PM02D / ESC / มอเตอร์ / ใบพัด / servo / GPS / telemetry จนจบขั้น 5
- ST-LINK ไม่ได้จ่ายไฟให้บอร์ด ไฟมาจาก USB-C เสมอ
- ST-LINK ตัว **clone**: ขา "3.3V" ของมันเป็นไฟ**ออก** → **ไม่ต่อ** เข้า VREF ของบอร์ด ต่อแค่ SWDIO, SWCLK, GND
  ST-LINK ของแท้ (V2/V3): ต่อ VREF/T_VCC ได้ (เป็นขาวัดแรงดัน)
- B901 RESET (ด้านบน) reset **ทั้ง H743 และ F100** พร้อมกัน, TP605 ก็เป็นเส้นเดียวกัน → ไม่ต้องต่อ TP605

---

## ขั้น 0: ไฟเลี้ยง (ก่อนแตะ firmware)

เสียบ USB-C (ผ่านตัววัดกระแส) แล้ววัดเทียบ TP104 GND (จุดสี่เหลี่ยมสีส้มใน board_map):

| จุด | ต้องได้ | ถ้าไม่ได้ |
|---|---|---|
| TP102 +5V | ≈ 4.7–5.1 V | ถอดทันที ไล่วงจร power mux / USB-C |
| TP101 +3V3 | 3.25–3.35 V | ถอด ไล่ regulator 3V3 |
| TP103 +3V3A | 3.25–3.35 V | sensor จะอ่านผิด ไล่ filter/regulator analog |
| TP601 (F1 VREF) | ≈ 3.3 V | F100 ไม่มีไฟ |
| กระแส USB | บอร์ดเปล่าน่าจะไม่กี่สิบ mA (**ค่าเดา** ยังไม่มีค่าวัดจริงของบอร์ดนี้) | > 300 mA หรือมีชิปร้อน → ถอดทันที (short / ชิ้นส่วนกลับทิศ) |

จดค่าที่วัดได้ลง checklist ของทีม hardware (P4-001…) ด้วย ค่ากระแสนี้จะเป็น baseline ของบอร์ด

---

## ขั้น 1: H743 bootloader

### ทาง A (แนะนำ): ST-LINK ผ่าน CN602 (ใต้บอร์ด)

| CN602 pin | สัญญาณ | ต่อเข้า ST-LINK |
|---|---|---|
| 1 | VREF 3V3 | T_VCC (ของแท้เท่านั้น, clone ไม่ต่อ) |
| 4 | SWDIO | SWDIO |
| 5 | SWCLK | SWCLK |
| 6 | GND | GND |
| 2, 3 | console TX/RX | (ไป USB-UART ดูขั้น 3) |

pin 1 = ฝั่งที่มีสามเหลี่ยม silkscreen ข้างคำว่า DBG (ดูภาพ zoom ใน board_map)

```bash
cd ~/data/Projects/ao_horizon_fw
tools/swd.sh h7 probe        # อ่านอย่างเดียว ไม่เขียน flash
```

ต้องเห็น:
```
== STM32H743 (FMU): DBGMCU_IDCODE 0x........  DEV_ID 0x450  REV_ID ...
== HSE bypass: READY ...                     ← oscillator 16 MHz (U202) ทำงาน
   flash size register: 2048 KB
```

| เห็น | แปลว่า | ทำ |
|---|---|---|
| `Error: open failed` | เครื่องไม่เห็น ST-LINK | `lsusb` ต้องมี 0483:3748 / 374b / 374f, ลองพอร์ต USB อื่น |
| ต่อ target ไม่ได้ / `unexpected DEV_ID` | สาย SWD | สลับ SWDIO↔SWCLK, เช็ค GND, ลด speed: `SWD_KHZ=100 tools/swd.sh h7 probe` |
| `HSE bypass: NOT READY` | ไม่มี clock เข้า PH0 | **หยุด** เช็คไฟ/ขา enable ของ U202 ก่อน (firmware ทุกตัวใช้ HSE, USB จะไม่ขึ้น) |

แล้วเขียน bootloader:
```bash
tools/swd.sh h7 flash-bl     # ต้องเห็น "Verified OK"
```
หลังเขียน: บอร์ด reset เข้า bootloader, **LED หลัก D901 (ตำแหน่งดูใน board_map) สีแดงกระพริบเร็ว** (~10 Hz) = รออยู่
`lsusb` ต้องเห็น `3185:0038` ชื่อ "PX4 BL AO-Horizon"
**USB ขึ้น = HSE 16 MHz + PLL ถูกจริง** (clock ของ USB มาจาก PLL3 ที่ใช้ HSE) ถ้าไม่ขึ้นดูตาราง "ถ้ามีปัญหา"

### ทาง B (ไม่มี ST-LINK): USB DFU ของ ST ผ่านปุ่ม BOOT0

1. `sudo apt install dfu-util` (ใน terminal จริง)
2. เสียบ USB-C, **กด B902 BOOT0 ค้าง** (ใต้บอร์ด ตรงข้ามปุ่ม RESET, ปุ่มเล็กใช้ไม้จิ้มฟัน) → กด-ปล่อย B901 RESET → ปล่อย BOOT0
3. `lsusb` ต้องเห็น `0483:df11 STM32 BOOTLOADER`
4. `tools/flash_dfu.sh`

✅ ใช้ได้จริงบน Rev A (2026-12-22): ROM DFU ขึ้น `0483:df11` แล้ว flash_dfu.sh เขียน bootloader จนบอร์ดขึ้นเป็น `3185:0038` (dfu-util จบด้วย rc=74 `get_status` หลัง `:leave` ซึ่งเป็นปกติ)
ถ้าไม่เห็น 0483:df11 → ใช้ทาง A

---

## ขั้น 2: PX4 app ผ่าน USB-C

```bash
tools/upload_usb.sh          # เช็คก่อนว่า image เป็น board_id 9710 แล้วรอบอร์ด
```
ปิด QGC ก่อน (แย่งพอร์ต) ถ้าบอร์ดอยู่ใน bootloader อยู่แล้วจะเริ่มเลย ถ้าไม่ก็กด RESET
ต้องเห็น `Erase ... Program ... Verify ... Rebooting.`

หรือใช้ QGC: Vehicle Setup → Firmware → ถอด-เสียบ USB → Advanced settings → Custom firmware file → `firmware/kmutnb_ao-horizon_default.px4`

หลัง reboot: USB เปลี่ยนชื่อเป็น "PX4 AO-Horizon", **LED สีฟ้ากระพริบเร็ว 10 Hz** = PX4 รันแล้ว แต่ยัง "not ready to arm" (ปกติบนโต๊ะ เพราะยังไม่ calibrate / ไม่มี GPS)

ถ้า USB upload ไม่ได้แต่ SWD ได้: `tools/swd.sh h7 flash-all` (bootloader + app ทีเดียว) แล้วค่อยไล่ USB ทีหลัง

---

## ขั้น 3: ดู console / NSH

**ผ่าน USB-C (ง่ายสุด):** ปิด QGC แล้ว
```bash
tools/nsh.py /dev/ttyACM0            # รันชุดคำสั่ง bring-up แล้วเก็บผลไว้ใน logs/nsh_<วันที่>.log
tools/nsh.py /dev/ttyACM0 "dmesg"    # หรือสั่งเอง
```

**ผ่าน CN602 (เห็น boot log ตั้งแต่บรรทัดแรก):** USB-UART 3.3 V: CN602 pin 2 → RX ของ adapter, pin 3 → TX ของ adapter, pin 6 → GND, 57600 8N1
```bash
tools/nsh.py /dev/ttyUSB0 --boot     # แล้วกด RESET
tools/nsh.py /dev/ttyUSB0 -i         # terminal (picocom, ออก Ctrl-A Ctrl-X)
```

ต้องเห็น (ชุดคำสั่ง default ของ nsh.py):

| คำสั่ง | ต้องได้ |
|---|---|
| `ver all` | `HW arch: KMUTNB_AO_HORIZON`, PX4 v1.16.2 |
| `dmesg` | ไม่มี `ERROR` แดง ๆ เรื่อง sensor; เห็น icm45686 ×2, icp201xx, bmp581, ist8310 start |
| `listener sensor_accel/gyro/baro/mag` | มีข้อมูลขึ้น, ค่าไม่ค้าง |
| `i2cdetect -b 2` | `0c` (IST8310), `46` (BMP581), `63` (ICP-20100) |
| `i2cdetect -b 4` | ยังว่าง (ยังไม่ต่อ PM02D); ต่อ PM02D แล้วต้องเห็น `45` |
| `px4io status` | ก่อนขั้น 4 จะ fail (F100 ยังว่าง) = ปกติ |
| `param show SYS_AUTOSTART` | 0 (ยังไม่ได้เลือก airframe, ตั้งใจไว้) |

---

## ผล sensor บน Rev A แผ่นแรก (2026-12-22)

PX4 ขึ้นแล้วแต่ driver ของ sensor บนบอร์ดทั้ง 5 ตัวไม่เจอชิป ผลที่วัดได้:

| ตัว | ผล (วัดจริง) | สรุป |
|---|---|---|
| IMU2 U402 | อ่านผ่าน I2C บนขา SPI ของมันเองได้: WHO_AM_I 0xE9, ความเร่ง 0.997 g, 35 °C, ขา INT1 ทำงาน แต่ดึง CS ลงแล้วชิปยังตอบ I2C และสาย CS (PE11) ไม่ถูกดึงขึ้นเหมือนสายอื่น | ชิปดี สาย **CS ไปไม่ถึงชิป** (pad 12 ของ U402 หรือขา 41 ของ H743) ดู `imu2_cs_pad12.png` |
| IMU1 U401 | เงียบทั้ง SPI และ I2C | ยังไม่รู้ pad ไหน |
| U501, U502, U503 | ไม่มี ACK ทุก address บน I2C2 | ยังไม่รู้ pad ไหน |

- ลายทองแดงในไฟล์ PCB ต่อครบทุก net (`tools/net_continuity.py`: 288 net, ขาด 0) จึงไม่ใช่ความผิดของ layout
- firmware ตั้งขากับบัสตรงกับ Pixhawk 6C และเครื่องมือสั่งขาตรงอ่าน IMU2 ได้จริง จึงไม่ใช่ firmware
- ทางแก้คือบัดกรีใหม่ (flux + ลมร้อน) ทีละตัว แล้วเช็คซ้ำทุกครั้ง:

```bash
python3 tools/bitbang_probe.py              # WHO_AM_I ทาง SPI ต้องได้ 0xE9, I2C2 ต้องมี ACK
python3 tools/bitbang_probe.py --imu-i2c IMU2   # อ่าน IMU ผ่าน I2C บนขา SPI + ทดสอบ pad CS และ INT1
python3 tools/bitbang_probe.py --float      # สาย CS/SCK/SDI ที่ถึงชิปจะลอยขึ้นเป็น 1
```

เครื่องมือนี้ยึดขา sensor ไว้จนกว่าจะ reboot ให้กด RESET ก่อนดูผลจาก driver ของ PX4

### เช็คทั้งบอร์ดรอบเย็น 2026-12-22

- `python3 tools/board_scan.py` (ขา H743 76 ขา, คู่ขาติดกัน 68 คู่): ไม่มีขาลัดกัน ไม่มีสายค้าง pull-up ของ I2C ทั้ง 3 บัสและของ SD อยู่ครบ รันเสร็จต้อง `reboot`
- app ใหม่ (build 2026-12-22 17:37) ลงแล้ว: แก้ "PX4IO Not Supported" (D21) และ "system power unavailable" (D22) ตอนนี้ px4io ฟ้องว่าคุยกับ IO ไม่ได้ ซึ่งถูกต้องเพราะ F100 ยังว่าง
- parameter เก็บใน flash ได้จริง: ตั้งค่า บันทึก รีบูต ค่ายังอยู่ (ข้อความ "param import failed" ตอนบูตแรกๆ เกิดจากยังไม่เคยบันทึกค่าใดเลย)
- IO firmware ที่ฝังใน app เป็นตัวของ AO-Horizon (md5 ตรงกับ `firmware/kmutnb_ao-horizon-io_default.bin`)

### เทส sensor หลังบอร์ดกลับจากช่าง

1. เสียบ USB-C วางบอร์ดราบ หงายด้านบน ไม่ขยับ รอ 15 วินาที
2. `python3 tools/sensor_test.py` ใช้ราว 10 วินาที ผ่านครบจะขึ้น `RESULT: 5 of 5 pass`
3. มีตัวไม่ผ่าน: `python3 tools/sensor_test.py --diagnose` วัดที่สายตรงๆ แล้วบอกว่าชิปเงียบ หรือขาไหนไม่ถึง ใช้ราว 1 นาที บอร์ดรีบูตเองตอนจบ
4. ผ่านครบแล้ว: `python3 tools/sensor_test.py --watch 60` แล้วเคาะบอร์ดกับตัว sensor เบาๆ รอยบัดกรีที่หลวมจะขึ้น `DROP-OUTS`

ตัวเทสอ่านอย่างเดียว ไม่เขียน flash หรือ parameter ผลดิบเก็บใน `logs/sensor_test_run_*.txt`

ขั้นต่ำที่ไปต่อได้คือ IMU 1 ตัว baro 1 ตัว เข็มทิศ 1 ตัว (เข็มทิศใช้ของ GPS ภายนอกแทนได้)

ผลก่อนส่งซ่อม (2026-12-22 18:30): ผ่าน 0 จาก 5 `--diagnose` ยืนยันซ้ำว่า U402 ตอบ WHO_AM_I 0xE9 ผ่าน I2C บนขา SPI ของมันและไม่เห็นสาย CS ส่วน U401 U501 U502 U503 เงียบ

## ขั้น 4: F100 (px4io) ผ่าน test pad ด้านบน

| Pad | สัญญาณ | ต่อ |
|---|---|---|
| TP603 | SWDIO | ST-LINK SWDIO |
| TP604 | SWCLK | ST-LINK SWCLK |
| TP606 | GND | ST-LINK GND |
| TP601 | F1 VREF 3V3 | T_VCC (ของแท้เท่านั้น) |
| TP602 | F1 console TX (115200) | RX ของ USB-UART ถ้าอยากดู (ไม่จำเป็น) |
| TP605 | RESET ของทั้งบอร์ด | **ไม่ต่อ** |

บัดกรีสายเล็กชั่วคราวหรือใช้ pogo pin เสียบ USB-C ไว้ (H743 จะรัน PX4 อยู่ก็ได้)
```bash
tools/swd.sh io probe        # DEV_ID 0x420, "HSE bypass: READY" (oscillator 24 MHz U302)
tools/swd.sh io flash-all    # IO bootloader ของ PX4 (stock, รันบน HSI) + px4io ของ AO-Horizon
```
หลังเขียน: LED ของ IO D902 (ข้าง F100) สีฟ้ากระพริบ = px4io รัน (heartbeat) และแดงกระพริบ = ยังไม่ได้คุยกับ FMU
กด RESET (B901) ให้ FMU boot ใหม่ แล้ว:
```bash
tools/nsh.py /dev/ttyACM0 "px4io status"     # ต้องตอบ ไม่ fail
tools/swd.sh io clock                         # ต้องเห็น "SYSCLK source: HSE ... HSEBYP=1"
```
- แดงบน D902 ควรหยุดกระพริบเมื่อ FMU ส่งค่า output มาให้ (link USART6 1.5 Mbps ทำงาน)
- `io clock` ได้ `PLL` แทน `HSE` → F100 ถอยไปใช้ HSI เพราะ U302 ไม่ทำงาน (link ยังรอดเพราะผมทำ fallback ไว้ แต่ต้องไล่ U302)
- ถ้าเขียนแค่ bootloader (`io flash-bl`): FMU จะ flash px4io ให้เองตอน boot (rcS: `px4io update`) เสียงบอกผลจะได้ยินเฉพาะถ้าต่อ GPS ที่มี buzzer

---

## ขั้น 5: เช็คทิศ sensor (ต้องทำก่อนบิน)

rotation ของ IMU ทั้งสองตัวและ IST8310 ตั้งเป็น `-R 0` **จากการอ่าน datasheet + มุม footprint (ASSUMED)** ต้องพิสูจน์บนโต๊ะ
หน้าบอร์ด = ลูกศร ▲ บน silkscreen = ขอบที่มี connector JST-GH

| ท่า | `listener sensor_accel` (m/s²) | หมุน แล้วดู `listener sensor_gyro` |
|---|---|---|
| วางราบ | z ≈ −9.8, x ≈ 0, y ≈ 0 | |
| ยกหน้า (▲) ขึ้นตั้งฉาก | x ≈ +9.8 | ตอนกำลังเงยหน้า: y > 0 |
| เอียงขวาลง | y ≈ −9.8 | ตอนกำลังเอียงขวา: x > 0 |
| เอียงซ้ายลง | y ≈ +9.8 | |
| หมุนหน้าไปทางขวา (มองจากบน ตามเข็ม) | | z > 0 |

- ทำกับ IMU ทั้งสองตัว: `listener sensor_accel -i 0` และ `-i 1` เครื่องหมายต้องตรงกัน
- ตอน calibrate accel ใน QGC ด้านที่ QGC ไฮไลต์ต้องตรงกับท่าที่ถืออยู่ ถ้าไม่ตรง = rotation ผิด
- Mag: หลัง calibrate compass เทียบ heading ใน QGC กับเข็มทิศมือถือที่ N/E/S/W ควรห่างไม่เกิน ~10°;
  ถ้าต่อ GPS ที่มี mag แล้วขึ้น "Compass inconsistent" = rotation ของตัวใดตัวหนึ่งผิด
- ถ้าผิด: แก้ `-R` ใน `boards/kmutnb/ao-horizon/init/rc.board_sensors` → `tools/build.sh all` → `tools/upload_usb.sh`

---

## LED

| LED | สภาพ | ความหมาย |
|---|---|---|
| D901 (หลัก) | แดงกระพริบเร็ว | bootloader รออยู่ (ไม่มี app หรือรอ upload) |
| D901 | ฟ้าติดชั่วครู่ใน bootloader | กำลังรับคำสั่งทาง USB |
| D901 | ฟ้า 10 Hz | PX4 รัน, not ready to arm (ปกติบนโต๊ะ) |
| D901 | ฟ้า 1 Hz | ready to arm |
| D901 | เขียวติดค้าง | armed |
| D901 | แดงกระพริบถี่มาก | CPU overload |
| D902 (IO) | ฟ้ากระพริบ | px4io รัน |
| D902 | แดงกระพริบ / ติด | ยังไม่ได้คุยกับ FMU / init error |
| D902 | เขียวหายใจ / ติด | disarmed / armed |

## ถ้ามีปัญหา

| อาการ | น่าจะเป็น | ทำ |
|---|---|---|
| หลัง flash-bl แล้ว USB ไม่ขึ้นเลย, LED ไม่กระพริบ | HSE/PLL ไม่ทำงาน | `tools/swd.sh h7 clock` → ต้องเห็น `PLL1 ... HSEBYP=1 HSERDY=1`; ถ้า HSERDY=0 ไล่ U202 |
| LED แดงกระพริบแต่ USB ไม่ขึ้น | สาย USB เป็นสายชาร์จ, D+/D− หรือ USBLC6 | เปลี่ยนสาย, `dmesg -w` ตอนเสียบ |
| upload แล้วบอกว่า board type ไม่ตรง | image ไม่ใช่ของ AO-Horizon | ใช้ `.px4` ใน `firmware/` เท่านั้น, **ห้ามใช้ `--force` กับ image ของ fmu-v6c** |
| app boot แล้วค้าง/รีบูตวน | hardfault | console CN602 + `--boot` ดู log, `hardfault_log show` |
| sensor ตัวไหนไม่ขึ้น | บัดกรี / address | `i2cdetect -b 2`, `icm45686 status`; จดแล้วส่งให้ผมไล่ |
| `px4io status` fail หลังขั้น 4 | link USART6 หรือ clock F100 | `tools/swd.sh io clock`, ดู TP602 console ของ F100 ที่ 115200 |
| ต้องการล้างทั้งชิป | | `tools/swd.sh h7 erase` / `tools/swd.sh io erase` แล้วเริ่มขั้น 1 ใหม่ |

## ไฟล์ใน `firmware/`

| ไฟล์ | ชิป | address | ใช้เมื่อ |
|---|---|---|---|
| `kmutnb_ao-horizon_bootloader.bin` | H743 | 0x08000000 | ขั้น 1 (`swd.sh h7 flash-bl` / `flash_dfu.sh`) |
| `kmutnb_ao-horizon_default.px4` | H743 | (ผ่าน bootloader) | ขั้น 2 (`upload_usb.sh` / QGC) |
| `kmutnb_ao-horizon_combined_bl+app.bin` | H743 | 0x08000000 | สำรอง: SWD ทีเดียวจบ |
| `px4_io-v2_bootloader.bin` | F100 | 0x08000000 | IO bootloader ของ PX4 (stock) |
| `kmutnb_ao-horizon-io_default.bin` | F100 | 0x08001000 | px4io ของบอร์ดนี้ (มีอยู่ใน app ด้วย สำหรับ auto-update) |
| `kmutnb_ao-horizon-io_combined_bl+app.bin` | F100 | 0x08000000 | ขั้น 4 (`swd.sh io flash-all`) |
| `BUILD_INFO.txt` | | | build จาก tree ไหน + md5 ทุกไฟล์ |

Rebuild: `tools/build.sh all` (≈ 2 นาที) แล้ว `python3 -I tools/check_pins.py` ต้อง PASS ก่อน flash ทุกครั้ง
เหตุผลของการตัดสินใจทั้งหมดอยู่ใน [`DECISIONS.md`](DECISIONS.md)
