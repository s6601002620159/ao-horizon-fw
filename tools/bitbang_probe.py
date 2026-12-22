#!/usr/bin/env python3
"""Talk to the AO-Horizon on-board sensors by toggling their pins from NSH (PX4 `gpio` command),
bypassing the STM32 SPI/I2C peripherals and the PX4 drivers.

Purpose: split "sensor hardware is dead" from "firmware bus setup is wrong". If a sensor answers
here but not to its PX4 driver, the fault is in the firmware (pins, AF, clocks, bus config).

  tools/bitbang_probe.py --watch 60 press test: repeat a short probe for 60 s, one line per pass
  tools/bitbang_probe.py --i2c1     scan the external GPS1 port (PB8/PB9) - known-good control
  tools/bitbang_probe.py --i2c4     scan the external AIR / power-module port (PD12/PD13)
  tools/bitbang_probe.py --imu-i2c [IMU1|IMU2]  read an ICM-45686 over I2C on its SPI pins: WHO_AM_I,
                                    CS-pad test, INT1-pad test, live accel/gyro/temperature
  tools/bitbang_probe.py --i2c2     I2C2 scan with the open-drain method proven on a real device
  tools/bitbang_probe.py --float    IMU CS/SCK/SDI left floating: does a chip pad pull the line up?
  tools/bitbang_probe.py --alt      IMUs by other routes: I2C on their SPI pins, SPI 3-wire (no SDO needed)
  tools/bitbang_probe.py --matrix   line states: idle under pull-up/down, bridge search, SDO drive check
  tools/bitbang_probe.py --full     every I2C2 address 0x08-0x77 + WHO_AM_I in SPI mode 0 and 3
  tools/bitbang_probe.py            I2C2 address probe (IST8310 0x0C, BMP581 0x46/0x47,
                                    ICP-20100 0x63/0x64, empty 0x50 as control) + ICM-45686
                                    WHO_AM_I over SPI1 and SPI4 (expect 0xE9)

It reconfigures the sensor pins as plain GPIOs until the next reboot. Nothing is written to flash
or params. Slow (one NSH command per pin edge over MAVLink): about 1-2 minutes.

Edge rules (the PX4 gpio command re-runs configgpio on every write, which first drives the pin LOW
and only then writes the value): never write the same level twice to SCL/SCK, and change SDA only
while SCL is low, except for START and STOP.
"""
import os, sys, re
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mavsh  # noqa: E402

SCL, SDA = 'B10', 'B11'


def w(pin, v, od=False):
    return 'gpio write %s %d %s--force' % (pin, v, 'OPENDRAIN ' if od else '')


def r(pin, pull=None):
    """Read a pin as an input; pull = 'PULLUP' / 'PULLDOWN' (internal ~40k) or None (floating)."""
    return 'gpio read %s %s--force' % (pin, pull + ' ' if pull else '')


def i2c_probe(addr):
    """Commands for START, address+W, read ACK on the 9th clock, STOP. Starts with SCL=1, SDA=1."""
    c = [w(SCL, 1, True), w(SDA, 1, True)]          # idle (glitches here = harmless START/STOP)
    c += [w(SDA, 0, True), w(SCL, 0, True)]         # START
    sda = 0
    for i in range(7, -1, -1):
        b = ((addr << 1) >> i) & 1                  # R/W bit = 0 (write)
        if b != sda:
            c.append(w(SDA, b, True)); sda = b
        c += [w(SCL, 1, True), w(SCL, 0, True)]
    if sda != 1:
        c.append(w(SDA, 1, True))                   # release SDA for the ACK
    c += [w(SCL, 1, True), r(SDA), w(SCL, 0, True)]  # 9th clock: SDA 0 = ACK
    c += [w(SDA, 0, True), w(SCL, 1, True), w(SDA, 1, True)]  # STOP
    return c


def spi_whoami(cs, sck, mosi, miso, pull=None):
    """SPI mode 3 read of ICM-45686 register 0x72 (WHO_AM_I, expect 0xE9)."""
    c = [w(sck, 1), w(cs, 1), w(cs, 0)]            # SCK idle high, select
    mo = None
    for i in range(7, -1, -1):
        b = ((0x80 | 0x72) >> i) & 1
        c.append(w(sck, 0))
        if b != mo:
            c.append(w(mosi, b)); mo = b
        c.append(w(sck, 1))                         # device samples on the rising edge
    for i in range(8):
        c += [w(sck, 0), w(sck, 1), r(miso, pull)]  # device shifts out on the falling edge
    c.append(w(cs, 1))
    return c


def spi_whoami_mode0(cs, sck, mosi, miso):
    """SPI mode 0 read of register 0x72 (SCK idle low; sample on rising, shift on falling)."""
    c = [w(sck, 0), w(cs, 1), w(cs, 0)]
    mo = None
    for i in range(7, -1, -1):
        b = ((0x80 | 0x72) >> i) & 1
        if b != mo:
            c.append(w(mosi, b)); mo = b
        c += [w(sck, 1), w(sck, 0)]                 # the last falling edge puts D7 on MISO
    for i in range(8):
        c += [r(miso), w(sck, 1), w(sck, 0)]
    c.append(w(cs, 1))
    return c


def release_all():
    """Leave every pin this tool drove as an input (nothing driven after the test)."""
    return [r(p) for p in ('A4', 'A5', 'A7', 'E11', 'E12', 'E14', SCL, SDA)]


def reads(results):
    """Values of the `gpio read` commands, in order."""
    out = []
    for cmd, txt in results:
        if cmd.startswith('gpio read'):
            m = re.search(r'^([01]) OK', txt, re.M)
            out.append(int(m.group(1)) if m else None)
        elif 'FAIL' in txt:
            raise SystemExit('!! NSH refused: %s\n%s' % (cmd, txt))
    return out


IMUS = {
    'IMU1 U401 (SPI1)': {'CS': 'A4', 'SCK': 'A5', 'SDI': 'A7', 'SDO': 'A6', 'INT1': 'C4'},
    'IMU2 U402 (SPI4)': {'CS': 'E11', 'SCK': 'E12', 'SDI': 'E14', 'SDO': 'E13', 'INT1': 'E15'},
}


def matrix():
    """Electrical state of every sensor line, without assuming the sensors work:
    1. idle: each line released and read under the internal pull-up and pull-down
       (float = nothing drives it, HELD = something holds it against the ~40k pull)
    2. drive: CS, SCK and SDI are driven high and low one at a time (their normal direction)
       while the other lines are read against the opposite pull: a line that follows = bridge
    3. WHO_AM_I read with SDO under pull-up and pull-down: equal bytes = the sensor drives SDO
    4. I2C2: SCL low must not pull SDA low and the reverse

    Every pull read is issued TWICE and only the second value is used: `gpio read` samples the pin
    well under a microsecond after it switches the pull on, before the line has moved, so a single
    read returns the level left by the previous command (found 2026-12-22: it made floating lines
    look "stuck").
    """
    steps = []                                   # (tag or None, command)

    def settled(tag, pin, pull):
        steps.extend([(None, r(pin, pull)), (tag, r(pin, pull))])

    for g, pins in IMUS.items():
        for name, pin in pins.items():
            settled(('idle', g, name, 'PU'), pin, 'PULLUP')
            settled(('idle', g, name, 'PD'), pin, 'PULLDOWN')
            steps.append((None, r(pin)))
    for g, pins in IMUS.items():
        for dname in ('CS', 'SCK', 'SDI'):
            for lvl in (1, 0):
                steps.append((None, w(pins[dname], lvl)))
                for oname, opin in pins.items():
                    if oname != dname:
                        settled(('drv', g, dname, lvl, oname), opin, 'PULLDOWN' if lvl else 'PULLUP')
                        steps.append((None, r(opin)))
            steps.append((None, r(pins[dname])))
    for g, pins in IMUS.items():
        for pull in ('PULLUP', 'PULLDOWN'):
            steps += [(None, r(pins['SDO'], pull))] * 2          # let the pull settle before the frame
            k = 0
            for c in spi_whoami(pins['CS'], pins['SCK'], pins['SDI'], pins['SDO'], pull):
                if c.startswith('gpio read'):
                    steps.append((('who', g, pull, k), c)); k += 1
                else:
                    steps.append((None, c))
    steps += [(None, r(SCL)), (None, r(SDA)),
              (None, w(SCL, 0, True)), (('i2c', 'SDA while SCL is driven low'), r(SDA)), (None, w(SCL, 1, True)),
              (None, w(SDA, 0, True)), (('i2c', 'SCL while SDA is driven low'), r(SCL)), (None, w(SDA, 1, True)),
              (('i2c', 'SCL idle'), r(SCL)), (('i2c', 'SDA idle'), r(SDA))]
    steps += [(None, c) for c in release_all()]
    print('== %d NSH commands, please wait' % len(steps), flush=True)
    res = mavsh.run([c for _, c in steps], echo=False)
    val = {}
    for (tag, cmd), (_, txt) in zip(steps, res):
        if 'FAIL' in txt:
            raise SystemExit('!! NSH refused: %s\n%s' % (cmd, txt))
        if tag:
            m = re.search(r'^([01]) OK', txt, re.M)
            val[tag] = int(m.group(1)) if m else None
    word = {(1, 0): 'float', (1, 1): 'HELD HIGH', (0, 0): 'HELD LOW', (0, 1): '?? (0 with pull-up, 1 with pull-down)'}
    for g, pins in IMUS.items():
        print('\n%s' % g)
        idle = {n: (val[('idle', g, n, 'PU')], val[('idle', g, n, 'PD')]) for n in pins}
        print('  idle :  ' + '   '.join('%s=%s' % (n, word.get(idle[n], idle[n])) for n in pins))
        for dname in ('CS', 'SCK', 'SDI'):
            notes = []
            for oname in pins:
                if oname == dname:
                    continue
                # read against the opposite pull: (0 while driver high, 1 while driver low) = independent
                hi, lo = val[('drv', g, dname, 1, oname)], val[('drv', g, dname, 0, oname)]
                if (hi, lo) == (1, 0):
                    notes.append('%s FOLLOWS (bridge?)' % oname)
                elif (hi, lo) != (0, 1):
                    notes.append('%s held %s/%s' % (oname, hi, lo))
            print('  drive %-3s -> %s' % (dname, ', '.join(notes) if notes else 'no other line follows'))
        for pull in ('PULLUP', 'PULLDOWN'):
            bits = [val[('who', g, pull, k)] for k in range(8)]
            print('  WHO_AM_I, SDO under %-8s: bits %s' % (pull, ''.join(str(b) for b in bits)))
    print('\nI2C2')
    for tag, v in val.items():
        if tag[0] == 'i2c':
            print('  %-28s %s' % (tag[1], v))
    print('(pins released to inputs)')


def watch(seconds):
    """Repeat a short probe and print one line per pass, for the press test: press each sensor
    down gently with a toothpick (not metal) and see whether any of them starts to answer."""
    import time
    names = [('IST8310', 0x0C), ('BMP581', 0x46), ('ICP-20100', 0x63)]
    cmds = []
    for _, a in names:
        cmds += i2c_probe(a)
    for pins in IMUS.values():
        cmds += [r(pins['SDO'], 'PULLDOWN')] * 2 + spi_whoami(pins['CS'], pins['SCK'], pins['SDI'], pins['SDO'], 'PULLDOWN')
    cmds += release_all()
    t0, hits, n = time.time(), 0, 0
    print('== press test for %d s: IMU byte 0xE9 or any ACK = that sensor answered' % seconds, flush=True)
    while time.time() - t0 < seconds:
        v = reads(mavsh.run(cmds, echo=False))
        acks = [nm for (nm, _), a in zip(names, v[:3]) if a == 0]
        rest = v[3:]
        imu = []
        for i in range(2):
            bits = rest[i * 10 + 2:i * 10 + 10]
            imu.append(sum((b or 0) << (7 - k) for k, b in enumerate(bits)))
        hit = bool(acks) or 0xE9 in imu
        hits += hit; n += 1
        print('%5.1f s  I2C: %-28s IMU1 0x%02X  IMU2 0x%02X %s' % (
            time.time() - t0, ', '.join(acks) if acks else 'no ACK', imu[0], imu[1], '  <== ANSWER' if hit else ''), flush=True)
    print('== %d passes, %d with an answer' % (n, hits))


class BB:
    """Bit-banged I2C master with emulated open drain: low = drive 0, high = input with the internal
    pull-up (the H7 never drives a line high, so it cannot fight a device). Collects (tag, command)
    steps; run() executes them and returns {tag: 0/1} for the tagged reads."""

    def __init__(self, scl, sda):
        self.scl, self.sda, self.steps, self.low = scl, sda, [], False

    def raw(self, cmd, tag=None):
        self.steps.append((tag, cmd))

    def _lo(self, pin):
        self.steps.append((None, w(pin, 0)))

    def _hi(self, pin, tag=None):
        self.steps.append((tag, r(pin, 'PULLUP')))

    def start(self):                      # also a repeated START (SCL is low on entry then)
        self._hi(self.sda); self._hi(self.scl); self._lo(self.sda); self._lo(self.scl)
        self.low = True

    def stop(self):
        if not self.low:
            self._lo(self.sda)
        self._hi(self.scl); self._hi(self.sda)
        self.low = False

    def wbyte(self, val, tag):
        for i in range(7, -1, -1):
            b = (val >> i) & 1
            if b and self.low:
                self._hi(self.sda); self.low = False
            elif not b and not self.low:
                self._lo(self.sda); self.low = True
            self._hi(self.scl); self._lo(self.scl)
        if self.low:
            self._hi(self.sda); self.low = False
        self._hi(self.scl); self._hi(self.sda, tag); self._lo(self.scl)      # 9th clock: 0 = ACK

    def rbyte(self, tag, ack):
        if self.low:
            self._hi(self.sda); self.low = False
        for k in range(8):
            self._hi(self.scl); self._hi(self.sda, (tag, k)); self._lo(self.scl)
        if ack:
            self._lo(self.sda); self._hi(self.scl); self._lo(self.scl); self._hi(self.sda)
        else:
            self._hi(self.scl); self._lo(self.scl)

    def probe(self, addr, tag):
        self.start(); self.wbyte(addr << 1, tag); self.stop()

    def read(self, addr, reg, n, tag):
        self.start(); self.wbyte(addr << 1, (tag, 'aw')); self.wbyte(reg, (tag, 'reg'))
        self.start(); self.wbyte(addr << 1 | 1, (tag, 'ar'))
        for i in range(n):
            self.rbyte((tag, i), ack=i < n - 1)
        self.stop()

    def write(self, addr, reg, val, tag):
        self.start(); self.wbyte(addr << 1, (tag, 'aw')); self.wbyte(reg, (tag, 'reg'))
        self.wbyte(val, (tag, 'val')); self.stop()

    def run(self):
        res = mavsh.run([c for _, c in self.steps], echo=False)
        val = {}
        for (tag, cmd), (_, txt) in zip(self.steps, res):
            if 'FAIL' in txt:
                raise SystemExit('!! NSH refused: %s\n%s' % (cmd, txt))
            if tag is not None:
                m = re.search(r'^([01]) OK', txt, re.M)
                val[tag] = int(m.group(1)) if m else None
        return val


def byte_of(val, tag, i=0):
    bits = [val.get(((tag, i), k)) for k in range(8)]
    return None if None in bits else int(''.join(map(str, bits)), 2)


def acks(val, tag):
    return ''.join('A' if val.get((tag, k)) == 0 else '-' for k in ('aw', 'reg', 'ar', 'val') if (tag, k) in val)


def imu_i2c(which='IMU2'):
    """Read an ICM-45686 over I2C on its own SPI pins (found 2026-12-22: U402 answers at 0x68 this
    way although it is silent on SPI). Checks, in order:
      1. WHO_AM_I (0x72, expect 0xE9)
      2. does the chip see its CS pin? With CS driven LOW a chip whose CS pad is connected leaves
         I2C mode and stops acknowledging; one that still acknowledges does not see the CS line
      3. INT1 pad: switch INT1 to push-pull and flip its polarity, watch the H7 pin follow
      4. real data: accel + gyro on, two burst reads of accel/gyro/temperature
    Register addresses for the data block (0x00-0x0D) and INT1_CONFIG2 bits are from memory of the
    datasheet (TDK site was down); the test is self-checking (|accel| must be about 1 g).
    """
    g = [k for k in IMUS if k.startswith(which)][0]
    pins = IMUS[g]
    A = 0x68
    bb = BB(pins['SCK'], pins['SDI'])
    bb.raw(w(pins['CS'], 1))
    bb.raw(r(pins['SDO'], 'PULLDOWN')); bb.raw(r(pins['SDO'], 'PULLDOWN'))      # AD0 = 0
    bb.probe(A, 'p0')
    bb.read(A, 0x72, 1, 'who')
    bb.raw(w(pins['CS'], 0)); bb.probe(A, 'p_cslow1'); bb.probe(A, 'p_cslow2')
    bb.raw(w(pins['CS'], 1)); bb.probe(A, 'p_cshigh')
    for name, reg in (('PWR_MGMT0', 0x10), ('INT1_CONFIG2', 0x18), ('ACCEL_CONFIG0', 0x1B), ('GYRO_CONFIG0', 0x1C)):
        bb.read(A, reg, 1, name)
    int1 = pins['INT1']
    for tag, v in (('int_a', 0x00), ('int_b', 0x01), ('int_c', 0x00)):          # push-pull, polarity 0/1/0
        bb.write(A, 0x18, v, tag)
        for pull in ('PULLUP', 'PULLDOWN'):
            bb.raw(r(int1, pull)); bb.raw(r(int1, pull), (tag, pull))
    bb.write(A, 0x10, 0x0F, 'pwr_on')                                           # accel + gyro low-noise
    bb.read(A, 0x10, 1, 'pwr_rb')
    bb.read(A, 0x00, 14, 'd1')
    bb.read(A, 0x00, 14, 'd2')
    bb.write(A, 0x10, 0x00, 'pwr_off')
    bb.write(A, 0x18, 0x04, 'int_restore')                                      # reset value (read on U402)
    bb.read(A, 0x18, 1, 'int_rb')
    for c in release_all():
        bb.raw(c)
    print('== %s over I2C on its SPI pins: %d NSH commands, please wait' % (g, len(bb.steps)), flush=True)
    v = bb.run()
    hx = lambda x: 'None' if x is None else '0x%02X' % x
    ack = lambda t: 'ACK' if v.get(t) == 0 else 'no ACK'
    who = byte_of(v, 'who')
    print('1. address 0x68: %s | WHO_AM_I = %s (expect 0xE9) [%s]' % (ack('p0'), hx(who), acks(v, 'who')))
    if v.get('p0') != 0:
        print('   -> the chip does not answer on I2C either, so nothing more can be read from it this way:\n'
              '      a power, GND, SCK or SDI pad is not joined, or the chip is dead (pins released to inputs)')
        return
    print('2. CS driven LOW : %s, %s | CS back HIGH: %s' % (ack('p_cslow1'), ack('p_cslow2'), ack('p_cshigh')))
    print('   -> ' + ('the chip still answers I2C with CS low: it does NOT see the CS line (pad 12 open)'
                      if v.get('p_cslow1') == 0 and v.get('p_cslow2') == 0 else
                      'the chip stops answering with CS low: it DOES see the CS line'))
    print('   reset-state registers: ' + ', '.join('%s=%s' % (n, hx(byte_of(v, n))) for n in ('PWR_MGMT0', 'INT1_CONFIG2', 'ACCEL_CONFIG0', 'GYRO_CONFIG0')))
    print('3. INT1 pin (H7 %s), read under pull-up / pull-down:' % int1)
    for tag, what in (('int_a', 'INT1_CONFIG2=0x00'), ('int_b', 'INT1_CONFIG2=0x01'), ('int_c', 'INT1_CONFIG2=0x00')):
        print('     %s [%s]: %s / %s' % (what, acks(v, tag), v.get((tag, 'PULLUP')), v.get((tag, 'PULLDOWN'))))
    print('   INT1_CONFIG2 put back to its reset value 0x04, read back: %s' % hx(byte_of(v, 'int_rb')))
    print('4. PWR_MGMT0 <- 0x0F [%s], read back %s' % (acks(v, 'pwr_on'), hx(byte_of(v, 'pwr_rb'))))
    fs = byte_of(v, 'ACCEL_CONFIG0')
    for tag in ('d1', 'd2'):
        raw = [byte_of(v, tag, i) for i in range(14)]
        print('   %s raw [%s]: %s' % (tag, acks(v, tag), ' '.join('--' if x is None else '%02X' % x for x in raw)))
        if None in raw:
            continue
        s16 = lambda a, b: (a << 8 | b) - (65536 if a & 0x80 else 0)
        for order, f in (('little-endian (low byte first)', lambda i: s16(raw[i + 1], raw[i])),
                         ('big-endian (high byte first)', lambda i: s16(raw[i], raw[i + 1]))):
            a = [f(0), f(2), f(4)]; gy = [f(6), f(8), f(10)]; t = f(12)
            line = '     as %-30s accel %s gyro %s temp raw %d = %.1f C (raw/128+25)' % (order, a, gy, t, t / 128 + 25)
            if fs is not None:
                full = {0: 32, 1: 16, 2: 8, 3: 4, 4: 2}.get((fs >> 4) & 7)
                if full:
                    norm = (sum(x * x for x in a) ** 0.5) * full / 32768
                    line += ' | |accel| = %.3f g at +-%d g' % (norm, full)
            print(line)
    print('   PWR_MGMT0 <- 0x00 [%s] (sensor back to sleep); pins released to inputs' % acks(v, 'pwr_off'))


def i2c2_rescan():
    """I2C2 (on-board baros + compass) scanned with the same open-drain method that is proven to
    see a real device (U402 over its SPI pins)."""
    bb = BB('B10', 'B11')
    for a_ in range(0x08, 0x78):
        bb.probe(a_, a_)
    bb.raw(r('B10')); bb.raw(r('B11'))
    print('== I2C2 0x08-0x77 with the validated method: %d NSH commands, please wait' % len(bb.steps), flush=True)
    v = bb.run()
    hit = ['0x%02X' % a_ for a_ in range(0x08, 0x78) if v.get(a_) == 0]
    print('   I2C2: %s (expected IST8310 0x0C, BMP581 0x46, ICP-20100 0x63)' % (', '.join(hit) if hit else 'no ACK at any address'))


def float_test():
    """Drive each IMU input line low, then high, then leave it floating (no pull) and read it at
    about 0, 1 and 2 s. A line that reaches a powered ICM-45686 pad drifts up to 1 (seen on U402
    SCK/SDI, which are proven connected); a line that stays or falls to 0 has nothing on it."""
    pins = [('%s %s' % (g.split()[0], k), pp[k]) for g, pp in IMUS.items() for k in ('CS', 'SCK', 'SDI', 'SDO', 'INT1')]
    # controls: H743 pins whose net has no other pad on the board (same pin types as the IMU lines)
    pins += [('ctrl PE10', 'E10'), ('ctrl PE9', 'E9'), ('ctrl PC5', 'C5'), ('ctrl PB1', 'B1'), ('ctrl PA8', 'A8')]
    cmds, tags = [], []
    for name, pin in pins:
        for lvl in (0, 1):
            cmds.append(w(pin, lvl)); tags.append(None)
            for k in range(3):
                cmds.append(r(pin)); tags.append((name, lvl, k))
                if k < 2:
                    cmds.append('sleep 1'); tags.append(None)
    cmds += release_all(); tags += [None] * len(release_all())
    res = mavsh.run(cmds, echo=False)
    val = {}
    for t, (c, txt) in zip(tags, res):
        if t:
            m = re.search(r'^([01]) OK', txt, re.M)
            val[t] = m.group(1) if m else '?'
    print('line left floating after being driven; reads at about 0 s, 1 s, 2 s')
    for name, pin in pins:
        print('  %-10s (H7 %-3s)  after LOW: %s   after HIGH: %s' % (
            name, pin, ' '.join(val[(name, 0, k)] for k in range(3)), ' '.join(val[(name, 1, k)] for k in range(3))))


def alt():
    """Other ways into the two ICM-45686 that do not need the SDO line:
    1. I2C on the IMU's own pins (the part also speaks I2C while CS is high): SCLK = SCL,
       SDI = SDA, SDO = AD0 (address bit). No pull-up resistors on these nets, so open drain is
       emulated: low = drive 0, high = input with the internal pull-up.
    2. SPI 3-wire: after the address byte the H7 lets go of SDI and reads the answer on SDI.
    A sensor that answers either way is alive and soldered on CS/SCLK/SDI; then only SDO is open.
    """
    lo = lambda pin: w(pin, 0)
    rel = lambda pin: r(pin, 'PULLUP')
    steps = []                                   # (tag or None, command)

    def i2c(tag, scl, sda, addr):
        steps.extend((None, c) for c in (rel(scl), rel(sda), lo(sda), lo(scl)))      # idle, START
        low = True
        for i in range(7, -1, -1):
            b = ((addr << 1) >> i) & 1
            if b and low:
                steps.append((None, rel(sda))); low = False
            elif not b and not low:
                steps.append((None, lo(sda))); low = True
            steps.extend([(None, rel(scl)), (None, lo(scl))])
        if low:
            steps.append((None, rel(sda)))
        steps.extend([(None, rel(scl)), (tag, rel(sda)),                              # 9th clock: 0 = ACK
                      (None, lo(scl)), (None, lo(sda)), (None, rel(scl)), (None, rel(sda))])   # STOP

    for g, pins in IMUS.items():
        steps.append((None, w(pins['CS'], 1)))
        for ad0, pull, addrs in ((0, 'PULLDOWN', range(0x08, 0x78)), (1, 'PULLUP', (0x68, 0x69))):
            steps += [(None, r(pins['SDO'], pull))] * 2
            for a_ in addrs:
                i2c(('i2c', g, ad0, a_), pins['SCK'], pins['SDI'], a_)
        for pull in ('PULLUP', 'PULLDOWN'):          # SPI 3-wire WHO_AM_I, answer read on SDI
            steps += [(None, w(pins['SCK'], 1)), (None, w(pins['CS'], 1)), (None, w(pins['CS'], 0))]
            mo = None
            for i in range(7, -1, -1):
                b = ((0x80 | 0x72) >> i) & 1
                steps.append((None, w(pins['SCK'], 0)))
                if b != mo:
                    steps.append((None, w(pins['SDI'], b))); mo = b
                steps.append((None, w(pins['SCK'], 1)))
            steps += [(None, r(pins['SDI'], pull))] * 2
            for k in range(8):
                steps += [(None, w(pins['SCK'], 0)), (None, w(pins['SCK'], 1)), (('3w', g, pull, k), r(pins['SDI'], pull))]
            steps.append((None, w(pins['CS'], 1)))
    steps += [(None, c) for c in release_all()]
    print('== %d NSH commands, please wait' % len(steps), flush=True)
    res = mavsh.run([c for _, c in steps], echo=False)
    val = {}
    for (tag, cmd), (_, txt) in zip(steps, res):
        if 'FAIL' in txt:
            raise SystemExit('!! NSH refused: %s\n%s' % (cmd, txt))
        if tag:
            m = re.search(r'^([01]) OK', txt, re.M)
            val[tag] = int(m.group(1)) if m else None
    for g in IMUS:
        print('\n%s' % g)
        for ad0 in (0, 1):
            acks = ['0x%02X' % t[3] for t, v in val.items() if t[0] == 'i2c' and t[1] == g and t[2] == ad0 and v == 0]
            n = sum(1 for t in val if t[0] == 'i2c' and t[1] == g and t[2] == ad0)
            print('  I2C on SCLK/SDI, AD0=%d, %3d addresses: %s' % (ad0, n, ', '.join(acks) if acks else 'no ACK'))
        for pull in ('PULLUP', 'PULLDOWN'):
            print('  SPI 3-wire WHO_AM_I, SDI under %-8s: bits %s' % (pull, ''.join(str(val[('3w', g, pull, k)]) for k in range(8))))
    print('(pins released to inputs)')


def main():
    global SCL, SDA
    if '--alt' in sys.argv:
        return alt()
    if '--imu-i2c' in sys.argv:
        i = sys.argv.index('--imu-i2c')
        return imu_i2c(sys.argv[i + 1] if len(sys.argv) > i + 1 else 'IMU2')
    if '--i2c2' in sys.argv:
        return i2c2_rescan()
    if '--float' in sys.argv:
        return float_test()
    # External ports, for a known-good control device (e.g. a TF-Luna in I2C mode, or a compass):
    # the scan is run with the pins as wired on the board and again with SCL/SDA swapped, so the
    # two data wires may be connected in either order.
    for flag, pins, label in (('--i2c1', ('B8', 'B9'), 'I2C1, GPS port CN705 (pin 4 SCL, pin 5 SDA)'),
                              ('--i2c4', ('D12', 'D13'), 'I2C4, AIR port CN703 (pin 2 SCL, pin 3 SDA)')):
        if flag in sys.argv:
            print('== %s' % label, flush=True)
            for order, (scl, sda) in (('as wired on the board', pins), ('SCL/SDA swapped', pins[::-1])):
                SCL, SDA = scl, sda
                plan = [('0x%02X' % a_, i2c_probe(a_)) for a_ in range(0x08, 0x78)]
                res = mavsh.run([c for _, cs in plan for c in cs] + [r(SCL), r(SDA)], echo=False)
                k, acks = 0, []
                for lab, cs in plan:
                    if reads(res[k:k + len(cs)])[0] == 0:
                        acks.append(lab)
                    k += len(cs)
                idle = reads(res[-2:])
                print('  %-22s lines idle SCL=%s SDA=%s | scan 0x08-0x77: %s' % (
                    order, idle[0], idle[1], ', '.join(acks) if acks else 'no ACK at any address'), flush=True)
            return
    if '--watch' in sys.argv:
        i = sys.argv.index('--watch')
        return watch(float(sys.argv[i + 1]) if len(sys.argv) > i + 1 else 60)
    if '--full' in sys.argv:
        return full()
    if '--matrix' in sys.argv:
        return matrix()
    plan = []
    for name, addr in [('empty (control)', 0x50), ('IST8310', 0x0C), ('BMP581', 0x46), ('BMP581 alt', 0x47),
                       ('ICP-20100', 0x63), ('ICP-20100 alt', 0x64)]:
        plan.append(('I2C2 0x%02X %s' % (addr, name), i2c_probe(addr), 'i2c'))
    plan.append(('SPI1 ICM-45686 U401 WHO_AM_I', spi_whoami('A4', 'A5', 'A7', 'A6'), 'spi'))
    plan.append(('SPI4 ICM-45686 U402 WHO_AM_I', spi_whoami('E11', 'E12', 'E14', 'E13'), 'spi'))
    cmds = [c for _, cs, _ in plan for c in cs] + release_all()
    print('== %d NSH commands, please wait' % len(cmds), flush=True)
    res = mavsh.run(cmds, echo=False)
    k = 0
    for label, cs, kind in plan:
        vals = reads(res[k:k + len(cs)]); k += len(cs)
        if kind == 'i2c':
            v = vals[0]
            print('%-34s %s' % (label, {0: 'ACK  <- device answers', 1: 'NACK', None: '?'}[v]))
        else:
            if None in vals:
                print('%-34s ? (read failed)' % label); continue
            byte = 0
            for b in vals:
                byte = (byte << 1) | b
            print('%-34s 0x%02X %s' % (label, byte, '<- correct (0xE9)' if byte == 0xE9 else '(expect 0xE9)'))


def full():
    """Every 7-bit I2C2 address, plus WHO_AM_I in SPI mode 0 and mode 3 on both IMUs."""
    plan = [('I2C2 0x%02X' % a, i2c_probe(a), 'i2c') for a in range(0x08, 0x78)]
    for tag, f in (('mode3', spi_whoami), ('mode0', spi_whoami_mode0)):
        plan.append(('SPI1 U401 WHO_AM_I %s' % tag, f('A4', 'A5', 'A7', 'A6'), 'spi'))
        plan.append(('SPI4 U402 WHO_AM_I %s' % tag, f('E11', 'E12', 'E14', 'E13'), 'spi'))
    cmds = [c for _, cs, _ in plan for c in cs] + release_all()
    print('== %d NSH commands, please wait' % len(cmds), flush=True)
    res = mavsh.run(cmds, echo=False)
    k, acks = 0, []
    for label, cs, kind in plan:
        vals = reads(res[k:k + len(cs)]); k += len(cs)
        if kind == 'i2c':
            if vals[0] == 0:
                acks.append(label)
        else:
            byte = 0
            for b in vals:
                byte = (byte << 1) | (b or 0)
            print('%-28s 0x%02X  bits %s %s' % (label, byte, ''.join(str(b) for b in vals),
                                              '<- correct' if byte == 0xE9 else '(expect 0xE9)'))
    print('I2C2 full scan 0x08-0x77: %s' % (', '.join(acks) if acks else 'no ACK at any address'))
    print('(pins released to inputs)')


if __name__ == '__main__':
    main()
