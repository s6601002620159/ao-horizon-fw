#!/usr/bin/env python3
"""Gate: the pins the firmware actually uses == the AO-Horizon Rev A netlist.

Reads the pin choices from the board sources (not from a hand-typed list):
  boards/kmutnb/ao-horizon/nuttx-config/include/board.h   AF pin macros
  boards/kmutnb/ao-horizon/src/board_config.h             LEDs, VBUS, buzzer
  boards/kmutnb/ao-horizon/src/spi.cpp                    CS / DRDY
  boards/kmutnb/ao-horizon/src/timer_config.cpp           PWM channels
  boards/kmutnb/ao-horizon-io/src/{board_config.h,timer_config.cpp}  F100 (px4io)
resolves each macro through the NuttX pinmap headers of the PX4 tree, maps the
port pin to its LQFP pin, and checks the net on that pad of U201 (H743) or U301
(F100) in ref/aoh_revA_pads.json (parsed from the Rev A kicad_pcb).

The LQFP100/LQFP48 pin tables below are the standard ST pinouts (DS12110 Table 9,
DS16455 Table 4). They are themselves checked against every pad whose net name
spells its port pin (H7_PE5, F1_PB12, ...), and against the power, clock, reset
and BOOT0 pads, so a wrong table fails the gate.

Exit 0 = PASS. Run: python3 -I tools/check_pins.py [--px4 ~/px4_y4]
"""
import json, os, re, sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PX4 = os.path.expanduser(sys.argv[sys.argv.index('--px4') + 1]) if '--px4' in sys.argv else os.path.expanduser('~/px4_y4')
FMU = os.path.join(REPO, 'boards/kmutnb/ao-horizon')
IO = os.path.join(REPO, 'boards/kmutnb/ao-horizon-io')
H7MAP = [os.path.join(PX4, 'platforms/nuttx/NuttX/nuttx/arch/arm/src/stm32h7/hardware', f)
         for f in ('stm32h7x3xx_pinmap.h', 'stm32h7x3xx_pinmap_legacy.h')]

# ---- standard ST package pinouts -------------------------------------------------
LQFP100 = ('PE2 PE3 PE4 PE5 PE6 VBAT PC13 PC14 PC15 VSS VDD PH0 PH1 NRST PC0 PC1 PC2_C PC3_C '
           'VSSA VREF+ VDDA PA0 PA1 PA2 PA3 VSS VDD PA4 PA5 PA6 PA7 PC4 PC5 PB0 PB1 PB2 PE7 PE8 '
           'PE9 PE10 PE11 PE12 PE13 PE14 PE15 PB10 PB11 VCAP1 VSS VDD PB12 PB13 PB14 PB15 PD8 PD9 '
           'PD10 PD11 PD12 PD13 PD14 PD15 PC6 PC7 PC8 PC9 PA8 PA9 PA10 PA11 PA12 PA13 VCAP2 VSS '
           'VDD PA14 PA15 PC10 PC11 PC12 PD0 PD1 PD2 PD3 PD4 PD5 PD6 PD7 PB3 PB4 PB5 PB6 PB7 BOOT0 '
           'PB8 PB9 PE0 PE1 VSS VDD').split()
LQFP48 = ('VBAT PC13 PC14 PC15 PD0 PD1 NRST VSSA VDDA PA0 PA1 PA2 PA3 PA4 PA5 PA6 PA7 PB0 PB1 PB2 '
          'PB10 PB11 VSS VDD PB12 PB13 PB14 PB15 PA8 PA9 PA10 PA11 PA12 PA13 VSS VDD PA14 PA15 PB3 '
          'PB4 PB5 PB6 PB7 BOOT0 PB8 PB9 VSS VDD').split()
assert len(LQFP100) == 100 and len(LQFP48) == 48

fails = []
passes = 0


def ok(cond, msg):
    global passes
    if cond:
        passes += 1
        print('  ok  ', msg)
    else:
        fails.append(msg)
        print('  FAIL', msg)


pads = json.load(open(os.path.join(REPO, 'ref/aoh_revA_pads.json')))
nets = {}
for ref, fp in pads.items():
    for num, net in fp['pads']:
        if net:
            nets.setdefault(net, []).append((ref, num, fp['value']))


def short(n):
    return (n or '').split('/')[-1]


def pad_net(ref, num):
    for n, net in pads[ref]['pads']:
        if n == str(num):
            return short(net)
    return None


def via_series_r(net_short):
    """Nets reached from net_short through one 2-pad resistor (22R series links)."""
    out = []
    full = [k for k in nets if short(k) == net_short]
    for k in full:
        for ref, num, val in nets[k]:
            if ref.startswith('R') and len(pads[ref]['pads']) == 2:
                other = [short(n) for p, n in pads[ref]['pads'] if p != num]
                out += [(ref, val, o) for o in other]
    return out


def endpoints(net_short):
    full = [k for k in nets if short(k) == net_short]
    return [(r, n, v) for k in full for (r, n, v) in nets[k]]


# ---- 1. the package tables against the board ---------------------------------------
print('1. package pin tables vs pads named after their port pin')
for ref, table, prefix in (('U201', LQFP100, 'H7_'), ('U301', LQFP48, 'F1_')):
    named = 0
    for num, net in pads[ref]['pads']:
        s = short(net)
        m = re.fullmatch(prefix + r'(P[A-H]\d+(?:_C)?)', s)
        if m:
            named += 1
            ok(table[int(num) - 1] == m.group(1), f'{ref}.{num} net {s} -> table says {table[int(num) - 1]}')
    ok(named >= 4, f'{ref}: {named} pads carry port-pin names (need >= 4 for the table check to mean anything)')
for ref, table, fixed in (('U201', LQFP100, {'NRST': 'H7_RESET_B', 'BOOT0': 'H7_BOOT0', 'PH0': 'H7_CLK_16M00',
                                              'VCAP1': 'H7_VCAP1', 'VCAP2': 'H7_VCAP2'}),
                          ('U301', LQFP48, {'NRST': 'F1_RESET_B', 'BOOT0': 'F1_BOOT0', 'PD0': 'F1_CLK_24M00',
                                            'VDDA': 'F1_VDDA'})):
    for name, want in fixed.items():
        num = table.index(name) + 1
        ok(pad_net(ref, num) == want, f'{ref}.{num} {name} is {pad_net(ref, num)} (want {want})')
    for i, name in enumerate(table):
        if name in ('VSS', 'VSSA'):
            ok(pad_net(ref, i + 1) == 'GND', f'{ref}.{i + 1} {name} on GND')
        if name in ('VDD', 'VBAT'):
            ok(pad_net(ref, i + 1) == '+3V3', f'{ref}.{i + 1} {name} on +3V3')

# ---- 2. resolve NuttX pin macros ---------------------------------------------------
macros = {}
for f in H7MAP:
    for line in open(f):
        m = re.match(r'#\s*define\s+(GPIO_\w+)\s+(.*)', line)
        if m and m.group(1) not in macros:
            macros[m.group(1)] = m.group(2)


def port_pin(expr, depth=0):
    m = re.search(r'GPIO_PORT([A-K])\s*\|\s*GPIO_PIN(\d+)', expr)
    if m:
        return f'P{m.group(1)}{m.group(2)}'
    for tok in re.findall(r'GPIO_\w+', expr):
        if tok in macros and depth < 6:
            r = port_pin(macros[tok], depth + 1)
            if r:
                return r
    return None


def h7_pad(pp):
    alias = {'PC2': 'PC2_C', 'PC3': 'PC3_C'}
    return LQFP100.index(alias.get(pp, pp)) + 1


CHECKED_H7, CHECKED_F1 = set(), set()


def check_h7(desc, pp, want):
    if pp is not None:
        CHECKED_H7.add(pp)
    if pp is None:
        ok(False, f'{desc}: could not resolve the pin')
        return
    num = h7_pad(pp)
    got = pad_net('U201', num)
    ok(re.fullmatch(want, got or '') is not None, f'H743 {desc:28s} {pp:5s} U201.{num:<3} net {got}  (want {want})')


print('\n2. H743 alternate-function pins from board.h')
board_h = open(os.path.join(FMU, 'nuttx-config/include/board.h')).read()
local = {}
for m in re.finditer(r'#define\s+(GPIO_\w+)\s+(.+)', board_h):
    local[m.group(1)] = m.group(2)
macros.update(local)  # board.h overrides
EXPECT_AF = {
    'GPIO_USART1_TX': 'TEL2_UART1_TX', 'GPIO_USART1_RX': 'TEL2_UART1_RX',
    'GPIO_USART2_TX': 'GPS1_UART2_TX', 'GPIO_USART2_RX': 'GPS1_UART2_RX',
    'GPIO_USART3_TX': 'DBG_UART3_TX', 'GPIO_USART3_RX': 'DBG_UART3_RX',
    'GPIO_USART6_TX': 'H7_UART6_TX', 'GPIO_USART6_RX': 'H7_UART6_RX',
    'GPIO_UART7_TX': 'TEL1_UART7_TX', 'GPIO_UART7_RX': 'TEL1_UART7_RX',
    'GPIO_UART8_TX': 'RNG_UART8_TX', 'GPIO_UART8_RX': 'RNG_UART8_RX',
    'GPIO_SPI1_SCK': 'IMU1_SPI1_CLK', 'GPIO_SPI1_MISO': 'IMU1_SPI1_SDO', 'GPIO_SPI1_MOSI': 'IMU1_SPI1_SDI',
    'GPIO_SPI4_SCK': 'IMU2_SPI4_CLK', 'GPIO_SPI4_MISO': 'IMU2_SPI4_SDO', 'GPIO_SPI4_MOSI': 'IMU2_SPI4_SDI',
    'GPIO_I2C1_SCL': 'GPS1_I2C1_SCL', 'GPIO_I2C1_SDA': 'GPS1_I2C1_SDA',
    'GPIO_I2C2_SCL': 'NAV_I2C2_SCL', 'GPIO_I2C2_SDA': 'NAV_I2C2_SDA',
    'GPIO_I2C4_SCL': 'EXT_I2C4_SCL', 'GPIO_I2C4_SDA': 'EXT_I2C4_SDA',
    'GPIO_I2C1_SCL_GPIO': 'GPS1_I2C1_SCL', 'GPIO_I2C1_SDA_GPIO': 'GPS1_I2C1_SDA',
    'GPIO_I2C2_SCL_GPIO': 'NAV_I2C2_SCL', 'GPIO_I2C2_SDA_GPIO': 'NAV_I2C2_SDA',
    'GPIO_I2C4_SCL_GPIO': 'EXT_I2C4_SCL', 'GPIO_I2C4_SDA_GPIO': 'EXT_I2C4_SDA',
    # SDMMC1 uses the NuttX names directly (no board remap)
    'GPIO_SDMMC1_D0': 'H7_SDMMC1_DAT0', 'GPIO_SDMMC1_D1': 'H7_SDMMC1_DAT1',
    'GPIO_SDMMC1_D2': 'H7_SDMMC1_DAT2', 'GPIO_SDMMC1_D3': 'H7_SDMMC1_DAT3',
    'GPIO_SDMMC1_CK': 'H7_SD_CLK', 'GPIO_SDMMC1_CMD': 'H7_SDMMC1_CMD',
    'GPIO_OTGFS_DM_0': 'USB_FS_D_N', 'GPIO_OTGFS_DP_0': 'USB_FS_D_P',
}
for mac, want in EXPECT_AF.items():
    check_h7(mac, port_pin(macros.get(mac, '')), want)
# every UART/SPI/I2C the defconfig enables must be in the table above
defcfg = open(os.path.join(FMU, 'nuttx-config/nsh/defconfig')).read()
for per in re.findall(r'CONFIG_STM32H7_((?:US|U)ART\d|SPI\d|I2C\d|SDMMC\d)=y', defcfg):
    ok(any(k.startswith('GPIO_' + per + '_') for k in EXPECT_AF), f'defconfig enables {per}: covered by the pin checks')

print('\n3. H743 GPIOs from board_config.h, spi.cpp, timer_config.cpp')
bc = open(os.path.join(FMU, 'src/board_config.h')).read()
for mac, want in (('GPIO_nLED_RED', 'LED_MAIN_RED_B'), ('GPIO_nLED_BLUE', 'LED_MAIN_BLUE_B'),
                  ('GPIO_nLED_GREEN', 'LED_MAIN_GREEN_B'), ('GPIO_OTGFS_VBUS', 'USB_FS_VBUS'),
                  ('GPIO_BUZZER_1', 'BUZZER_TIM3_CH3')):
    m = re.search(r'#define\s+' + mac + r'\b(.*)', bc)
    check_h7(mac, port_pin(m.group(1)) if m else None, want)
m = re.search(r'#define\s+GPIO_TONE_ALARM\s+(\w+)', bc)
check_h7('GPIO_TONE_ALARM (TIM3_CH3 AF)', port_pin(macros.get(m.group(1), '')) if m else None, 'BUZZER_TIM3_CH3')
ok(re.search(r'GPIO_OTGFS_VBUS.*GPIO_FLOAT', bc) is not None, 'PA9 VBUS is a plain input, no pull (SW-2)')

spi = open(os.path.join(FMU, 'src/spi.cpp')).read()
bus_want = {'SPI1': ('IMU1_SPI1_CS', 'IMU1_INT1'), 'SPI4': ('IMU2_SPI4_CS', 'IMU2_INT1')}
found_bus = set()
# split at each initSPIBus( so a bus body can contain any number of '}' (CS{..}, DRDY{..})
for chunk in re.split(r'(?=initSPIBus\()', spi)[1:]:
    bm = re.match(r'initSPIBus\(SPI::Bus::(SPI\d)(.*)', chunk, re.S)
    bus = bm.group(1)
    found_bus.add(bus)
    for dm in re.finditer(r'SPI::CS\{GPIO::Port([A-K]),\s*GPIO::Pin(\d+)\}(?:,\s*SPI::DRDY\{GPIO::Port([A-K]),\s*GPIO::Pin(\d+)\})?', bm.group(2)):
        check_h7(f'{bus} chip select', f'P{dm.group(1)}{dm.group(2)}', bus_want.get(bus, ('?', '?'))[0])
        ok(dm.group(3) is not None, f'{bus}: data-ready pin parsed from spi.cpp')
        if dm.group(3):
            check_h7(f'{bus} data ready', f'P{dm.group(3)}{dm.group(4)}', bus_want.get(bus, ('?', '?'))[1])
ok(found_bus == {'SPI1', 'SPI4'}, f'spi.cpp buses {sorted(found_bus)} == [SPI1, SPI4]')

tim = open(os.path.join(FMU, 'src/timer_config.cpp')).read()
chans = re.findall(r'initIOTimerChannel\(io_timers,\s*\{Timer::Timer(\d+),\s*Timer::Channel(\d)\},\s*\{GPIO::Port([A-K]),\s*GPIO::Pin(\d+)\}', tim)
ok(len(chans) == 4, f'{len(chans)} FMU PWM channels (want 4: AUX1-4)')
for i, (t, c, p, n) in enumerate(chans):
    check_h7(f'PWM out {i + 1} TIM{t}_CH{c}', f'P{p}{n}', rf'AUX{i + 1}_TIM{t}_CH{c}')

print('\n4. F100 (px4io-v2 pins) against U301')


def check_f1(desc, pp, want):
    CHECKED_F1.add(pp)
    num = LQFP48.index(pp) + 1
    got = pad_net('U301', num)
    ok(re.fullmatch(want, got or '') is not None, f'F100 {desc:28s} {pp:5s} U301.{num:<3} net {got}  (want {want})')


iobc = open(os.path.join(IO, 'src/board_config.h')).read()


def f1_macro(mac):
    m = re.search(r'#define\s+' + mac + r'\b.*?GPIO_PORT([A-E])\|GPIO_PIN(\d+)', iobc)
    return f'P{m.group(1)}{m.group(2)}' if m else None


for mac, want in (('GPIO_LED_BLUE', 'LED_IO_BLUE_B'), ('GPIO_LED_AMBER', 'LED_IO_RED_B'),
                  ('GPIO_LED_GREEN', 'LED_IO_GREEN_B'), ('GPIO_LED_SAFETY', 'GPS1_SAFETY_LED_B'),
                  ('GPIO_BTN_SAFETY', 'GPS1_SAFETY_SWITCH'), ('GPIO_PPM_IN', 'RCIN_TIM1_CH1'),
                  ('GPIO_ADC_VSERVO', 'F1_ADC1_IN4'), ('GPIO_SBUS_INPUT', 'F1_PB11'),
                  ('GPIO_USART1_RX_SPEKTRUM', 'F1_PA10')):
    pp = f1_macro(mac)
    if pp is None:
        ok(False, f'{mac}: not found in io board_config.h')
    else:
        check_f1(mac, pp, want)
iotim = open(os.path.join(IO, 'src/timer_config.cpp')).read()
ichans = re.findall(r'initIOTimerChannel\(io_timers,\s*\{Timer::Timer(\d+),\s*Timer::Channel(\d)\},\s*\{GPIO::Port([A-E]),\s*GPIO::Pin(\d+)\}', iotim)
ok(len(ichans) == 8, f'{len(ichans)} px4io PWM channels (want 8: MAIN1-8)')
for i, (t, c, p, n) in enumerate(ichans):
    check_f1(f'MAIN{i + 1} TIM{t}_CH{c}', f'P{p}{n}', rf'MAIN{i + 1}_TIM{t}_CH{c}')
# F100 USART2 (FMU link) is fixed on PA2/PA3 (px4io PX4FMU_SERIAL_BASE = USART2, no remap), USART1 TX PA9 console
check_f1('USART2_TX (link to FMU)', 'PA2', 'F1_UART2_TX')
check_f1('USART2_RX (link from FMU)', 'PA3', 'F1_UART2_RX')
check_f1('USART1_TX (px4io console)', 'PA9', 'DBG_UART1_TX')
# px4io decides 'Pixhawk 2 (Cube)' from PC14/PC15; floating pins read PH1 (blue LED on, no heater on PB14)
ok(endpoints('F1_PC14') == [('U301', '3', 'STM32F100C8T6B')] and endpoints('F1_PC15') == [('U301', '4', 'STM32F100C8T6B')],
   'F100 PC14/PC15 float: SENSE_PIXHAWK2() reads false (PB14 stays the blue LED, not a heater output)')
# all IO LEDs are common-anode (active low): every LED_* macro in the IO board_config must invert
for led in ('LED_BLUE', 'LED_AMBER', 'LED_SAFETY', 'LED_GREEN'):
    m = re.search(r'#define\s+' + led + r'\(on_true\)\s+(.*)', iobc)
    ok(m is not None and '!(on_true)' in m.group(1), f'px4io {led}() drives active low (D902 common anode / safety LED sink)')
iocfg = open(os.path.join(IO, 'nuttx-config/nsh/defconfig')).read()
ok('CONFIG_STM32_USART2=y' in iocfg and 'CONFIG_STM32_USART2_SERIALDRIVER' not in iocfg.replace('# CONFIG_STM32_USART2_SERIALDRIVER is not set', ''),
   'px4io defconfig: USART2 enabled, owned by px4io (not a NuttX serial driver)')
ok('CONFIG_ARCH_BOARD_STM32_CUSTOM_CLOCKCONFIG=y' in iocfg, 'px4io defconfig: board clock hook (HSE bypass) enabled')
ok('STM32_HSEBYP_ENABLE' in board_h, 'H743 board.h: STM32_HSEBYP_ENABLE (16 MHz CMOS oscillator)')

print('\n5. what the MCU nets reach (series resistors, connectors, chips)')
links = [('F1_UART2_TX', 'H7_UART6_RX'), ('F1_UART2_RX', 'H7_UART6_TX')]
for a, b in links:
    ok(any(o == b for _, _, o in via_series_r(a)), f'{a} -> 22R -> {b} (TX crosses to RX)')
conn = [('TEL1_UART7_TX', 'CN701', '2'), ('TEL1_UART7_RX', 'CN701', '3'),
        ('TEL2_UART1_TX', 'CN702', '2'), ('TEL2_UART1_RX', 'CN702', '3'),
        ('GPS1_UART2_TX', 'CN705', '2'), ('GPS1_UART2_RX', 'CN705', '3'),
        ('RNG_UART8_TX', 'CN704', '2'), ('RNG_UART8_RX', 'CN704', '3'),
        ('DBG_UART3_TX', 'CN602', '2'), ('DBG_UART3_RX', 'CN602', '3')]
for mcu_net, cn, pin in conn:
    far = [o for _, _, o in via_series_r(mcu_net)]
    reached = any((r, n) == (cn, pin) for f in far for (r, n, v) in endpoints(f))
    ok(reached, f'{mcu_net} -> 22R -> {cn} pin {pin}')
for net, ref, pin in (('GPS1_I2C1_SCL', 'CN705', '4'), ('GPS1_I2C1_SDA', 'CN705', '5'),
                      ('EXT_I2C4_SCL', 'CN101', '3'), ('EXT_I2C4_SDA', 'CN101', '4'),
                      ('EXT_I2C4_SCL', 'CN703', '2'), ('EXT_I2C4_SDA', 'CN703', '3'),
                      ('IMU1_SPI1_CS', 'U401', '12'), ('IMU1_SPI1_CLK', 'U401', '13'),
                      ('IMU1_SPI1_SDI', 'U401', '14'), ('IMU1_SPI1_SDO', 'U401', '1'), ('IMU1_INT1', 'U401', '4'),
                      ('IMU2_SPI4_CS', 'U402', '12'), ('IMU2_SPI4_CLK', 'U402', '13'),
                      ('IMU2_SPI4_SDI', 'U402', '14'), ('IMU2_SPI4_SDO', 'U402', '1'), ('IMU2_INT1', 'U402', '4'),
                      ('NAV_I2C2_SCL', 'U501', '2'), ('NAV_I2C2_SDA', 'U501', '4'),
                      ('NAV_I2C2_SCL', 'U502', '2'), ('NAV_I2C2_SDA', 'U502', '4'),
                      ('NAV_I2C2_SCL', 'U503', '1'), ('NAV_I2C2_SDA', 'U503', '16')):
    ok((ref, pin) in [(r, n) for r, n, v in endpoints(net)], f'{net} reaches {ref}.{pin}')
# I2C address straps used in rc.board_sensors
ok(pad_net('U501', 6) == 'BARO1_AD0' and any(r == 'NT501' for r, n, v in endpoints('BARO1_AD0')),
   'ICP-20100 AD0 -> net tie to GND (address 0x63, icp201xx default)')
ok(any(r == 'NT502' for r, n, v in endpoints('BARO2_SA0')), 'BMP581 SDO/SA0 -> net tie to GND (address 0x46)')
rcs = open(os.path.join(FMU, 'init/rc.board_sensors')).read()
ok('bmp581 -I -b 2 -a 0x46' in rcs and 'icp201xx -I -b 2' in rcs and 'ist8310 -I -b 2 -a 0xc' in rcs,
   'rc.board_sensors starts the I2C2 sensors on bus 2 with the strapped addresses')
ok('icm45686 -s -b 1' in rcs and 'icm45686 -s -b 4' in rcs, 'rc.board_sensors starts both ICM-45686 (SPI1, SPI4)')


print('\n6. reverse sweep: every pin any board source names must have been checked above')


def strip_comments(t):
    t = re.sub(r'/\*.*?\*/', '', t, flags=re.S)
    return re.sub(r'//[^\n]*', '', t)


def sweep(root, resolve_macros, checked, chip, ref, table, known_extra):
    found = {}
    for dp, dn, fn in os.walk(root):
        for f in fn:
            if not f.endswith(('.h', '.c', '.cpp')):
                continue
            path = os.path.join(dp, f)
            t = strip_comments(open(path).read())
            for m in re.finditer(r'GPIO_PORT([A-K])\s*\|\s*GPIO_PIN(\d+)', t):
                found.setdefault(f'P{m.group(1)}{m.group(2)}', set()).add(os.path.relpath(path, REPO))
            for m in re.finditer(r'GPIO::Port([A-K]),\s*GPIO::Pin(\d+)', t):
                found.setdefault(f'P{m.group(1)}{m.group(2)}', set()).add(os.path.relpath(path, REPO))
            if resolve_macros:
                for tok in set(re.findall(r'\bGPIO_[A-Z0-9_]+\b', t)):
                    pp = port_pin(macros.get(tok, '')) if tok in macros else None
                    if pp:
                        found.setdefault(pp, set()).add(os.path.relpath(path, REPO) + ':' + tok)
    for pp in sorted(found):
        if pp in checked:
            continue
        num = table.index({'PC2': 'PC2_C', 'PC3': 'PC3_C'}.get(pp, pp)) + 1
        net = pad_net(ref, num)
        why = known_extra.get(pp)
        ok(why is not None, f'{chip} {pp} ({ref}.{num} net {net}) used in {sorted(found[pp])[:3]} '
                            + (f'-> reviewed: {why}' if why else '-> NOT covered by any check: review it'))


sweep(FMU, True, CHECKED_H7, 'H743', 'U201', LQFP100, {})
IO_REVIEWED = {  # stock io-v2 pins with no AO-Horizon function; nets checked 2026-12-18
    'PC14': 'board-sense input, net floats -> not Pixhawk 2 (checked in section 4)',
    'PC15': 'board-sense input, net floats -> not Pixhawk 2 (checked in section 4)',
    'PC13': 'Spektrum power enable output, net goes nowhere',
    'PB4': 'SBUS output enable, net goes nowhere',
    'PB10': 'SBUS output, net goes nowhere',
    'PA15': 'servo-fault input with pull-up, net goes nowhere, unused by px4iofirmware',
    'PA12': 'PWM-RSSI input, 10k pull-down R308, nothing drives it (SW-5)',
    'PA5': 'stock ADC_RSSI input = +VSERVO2 sense on this board (3:1 divider); px4io reports it as RC RSSI '
           '(cosmetic, only for RC through IO); reading it as rail voltage needs a px4io change (P2-005)',
}
for pin, net in (('PC13', 'F1_PC13'), ('PB4', 'F1_PB4'), ('PB10', 'F1_PB10'), ('PA15', 'F1_PA15')):
    ok(endpoints(net) == [('U301', str(LQFP48.index(pin) + 1), 'STM32F100C8T6B')], f'F100 {pin}: net {net} reaches only the MCU pin')
ok(sorted(r for r, n, v in endpoints('F1_PA12')) == ['R308', 'U301'], 'F100 PA12: only R308 pull-down on the net')
ok(any(r == 'R306' for r, n, v in endpoints('F1_ADC1_IN5')), 'F100 PA5: +VSERVO2 sense through R306')
sweep(IO, False, CHECKED_F1, 'F100', 'U301', LQFP48, IO_REVIEWED)

print(f'\n{passes} checks passed, {len(fails)} failed')
if fails:
    print('FAILED:')
    for f in fails:
        print('  -', f)
    sys.exit(1)
print('PASS')
