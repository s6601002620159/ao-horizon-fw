#!/usr/bin/env python3
"""Talk to the AO-Horizon on-board sensors by toggling their pins from NSH (PX4 `gpio` command),
bypassing the STM32 SPI/I2C peripherals and the PX4 drivers.

Purpose: split "sensor hardware is dead" from "firmware bus setup is wrong". If a sensor answers
here but not to its PX4 driver, the fault is in the firmware (pins, AF, clocks, bus config).

  tools/bitbang_probe.py --watch 60 press test: repeat a short probe for 60 s, one line per pass
  tools/bitbang_probe.py --i2c1     scan the external GPS1 port (PB8/PB9) - known-good control
  tools/bitbang_probe.py --i2c4     scan the external AIR / power-module port (PD12/PD13)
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


def main():
    global SCL, SDA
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
