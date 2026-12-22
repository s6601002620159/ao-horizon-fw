#!/usr/bin/env python3
"""Talk to the AO-Horizon on-board sensors by toggling their pins from NSH (PX4 `gpio` command),
bypassing the STM32 SPI/I2C peripherals and the PX4 drivers.

Purpose: split "sensor hardware is dead" from "firmware bus setup is wrong". If a sensor answers
here but not to its PX4 driver, the fault is in the firmware (pins, AF, clocks, bus config).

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


def r(pin):
    return 'gpio read %s --force' % pin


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


def spi_whoami(cs, sck, mosi, miso):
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
        c += [w(sck, 0), w(sck, 1), r(miso)]        # device shifts out on the falling edge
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


def main():
    if '--full' in sys.argv:
        return full()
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
