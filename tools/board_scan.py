#!/usr/bin/env python3
"""Whole-MCU pin scan of the AO-Horizon H743 from NSH (PX4 `gpio` command over the MAVLink shell).

  1. level test: every usable pin is read under the internal pull-up and pull-down (~40k).
     follows the pull = nothing holds it; stays 1 = pulled/driven high; stays 0 = pulled/driven low.
     The result is compared with what the netlist says should be on the pin (pull-up resistors on
     I2C and SD lines, 10k pull-down on the buzzer gate, ...).
  2. bridge test: for each pair of neighbouring LQFP pins one pin is driven and the other is read
     against the opposite pull. A neighbour that follows = solder bridge between the two leads.

Not touched at all: PH0/PH1 (clock), PA11/PA12 (USB), PA13/PA14 (SWD). Read only: PA9 (VBUS sense),
sensor outputs (SDO, INT1). I2C lines are only ever driven LOW.
Every pull read is issued twice and the second value is used (a single read samples before the
line has moved). Pins are left as inputs: reboot the board afterwards.

  python3 tools/board_scan.py            # run on the board (about 1 minute)
  python3 tools/board_scan.py --selftest # check the scan logic on a simulated board with faults
"""
import os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

LQFP100 = ('PE2 PE3 PE4 PE5 PE6 VBAT PC13 PC14 PC15 VSS VDD PH0 PH1 NRST PC0 PC1 PC2 PC3 '
           'VSSA VREF+ VDDA PA0 PA1 PA2 PA3 VSS VDD PA4 PA5 PA6 PA7 PC4 PC5 PB0 PB1 PB2 PE7 PE8 '
           'PE9 PE10 PE11 PE12 PE13 PE14 PE15 PB10 PB11 VCAP VSS VDD PB12 PB13 PB14 PB15 PD8 PD9 '
           'PD10 PD11 PD12 PD13 PD14 PD15 PC6 PC7 PC8 PC9 PA8 PA9 PA10 PA11 PA12 PA13 VCAP VSS '
           'VDD PA14 PA15 PC10 PC11 PC12 PD0 PD1 PD2 PD3 PD4 PD5 PD6 PD7 PB3 PB4 PB5 PB6 PB7 BOOT0 '
           'PB8 PB9 PE0 PE1 VSS VDD').split()
NEVER = {'PH0', 'PH1', 'PA11', 'PA12', 'PA13', 'PA14'}
READ_ONLY = {'PA9', 'PA6', 'PE13', 'PC4', 'PE15'}          # VBUS sense, IMU SDO and INT1 outputs
LOW_ONLY = {'PB8', 'PB9', 'PB10', 'PB11', 'PD12', 'PD13'}   # I2C lines
# what the netlist puts on the pin: U = pull-up resistor, D = pull-down strong enough to win
# against the internal pull-up, ? = not judged (LED cathodes, analog-switch pads)
EXPECT = {p: 'U' for p in ('PB8', 'PB9', 'PB10', 'PB11', 'PD12', 'PD13', 'PC8', 'PC9', 'PC10', 'PC11', 'PD2', 'PA9')}
EXPECT.update({'PB0': 'D', 'PE2': '?', 'PE3': '?', 'PE4': '?', 'PC2': '?', 'PC3': '?'})
# PA10 = OTG_FS_ID: the USB PHY keeps its own ID pull-up on the pad once USB is running, whatever the
# GPIO mode (ST community reports; seen on Rev A 2026-12-22: reads 1 even right after `gpio write 0`,
# while its neighbour PA9 does not follow). Unused pin on this board, so it is not judged.
EXPECT['PA10'] = '?'
WHAT = {'PE2': 'LED red', 'PE3': 'LED blue', 'PE4': 'LED green', 'PA0': 'AUX1', 'PA1': 'AUX2', 'PA2': 'AUX3', 'PA3': 'AUX4',
        'PA4': 'IMU1 CS', 'PA5': 'IMU1 SCK', 'PA6': 'IMU1 SDO', 'PA7': 'IMU1 SDI', 'PC4': 'IMU1 INT1', 'PB0': 'buzzer',
        'PE7': 'TEL1 RX', 'PE8': 'TEL1 TX', 'PE11': 'IMU2 CS', 'PE12': 'IMU2 SCK', 'PE13': 'IMU2 SDO', 'PE14': 'IMU2 SDI',
        'PE15': 'IMU2 INT1', 'PB10': 'I2C2 SCL', 'PB11': 'I2C2 SDA', 'PB14': 'TEL2 TX', 'PB15': 'TEL2 RX', 'PD8': 'console TX',
        'PD9': 'console RX', 'PD12': 'I2C4 SCL', 'PD13': 'I2C4 SDA', 'PC6': 'to F100 RX', 'PC7': 'from F100 TX',
        'PC8': 'SD D0', 'PC9': 'SD D1', 'PA9': 'VBUS sense', 'PC10': 'SD D2', 'PC11': 'SD D3', 'PC12': 'SD CLK', 'PD2': 'SD CMD',
        'PD5': 'GPS TX', 'PD6': 'GPS RX', 'PB8': 'I2C1 SCL', 'PB9': 'I2C1 SDA', 'PE0': 'LIDAR RX', 'PE1': 'LIDAR TX'}
CORNERS = {25, 50, 75, 100}                                  # pin n and n+1 sit on different sides


def g(p):
    return p[1:]


def w(p, v):
    return 'gpio write %s %d --force' % (g(p), v)


def r(p, pull=None):
    return 'gpio read %s %s--force' % (g(p), pull + ' ' if pull else '')


def gpio(n):
    return LQFP100[n - 1].startswith('P') and LQFP100[n - 1] not in NEVER


def scan(run):
    steps = []                                              # (tag, cmd)

    def settled(tag, p, pull):
        steps.extend([(None, r(p, pull)), (tag, r(p, pull))])

    pins = [p for p in LQFP100 if p.startswith('P') and p not in NEVER]
    for p in pins:
        settled(('lvl', p, 'U'), p, 'PULLUP'); settled(('lvl', p, 'D'), p, 'PULLDOWN')
        steps.append((None, r(p)))                          # leave no pull behind: it would fight a bridged neighbour
    pairs = []
    for n in range(1, 100):
        if n in CORNERS or not (gpio(n) and gpio(n + 1)):
            continue
        a, b = LQFP100[n - 1], LQFP100[n]
        if a in READ_ONLY and b in READ_ONLY:
            pairs.append((a, b, None)); continue
        drv, rd = (b, a) if a in READ_ONLY else (a, b)
        pairs.append((a, b, (drv, rd)))
        steps.append((None, w(drv, 0))); settled(('br', a, b, 0), rd, 'PULLUP')
        if drv not in LOW_ONLY:
            steps.append((None, w(drv, 1))); settled(('br', a, b, 1), rd, 'PULLDOWN')
        steps.append((None, r(drv))); steps.append((None, r(rd)))
    res = run([c for _, c in steps], echo=False)
    val = {}
    for (tag, cmd), (_, txt) in zip(steps, res):
        if 'FAIL' in txt or 'invalid' in txt.lower():
            raise SystemExit('!! NSH refused: %s\n%s' % (cmd, txt))
        if tag:
            m = re.search(r'^([01]) OK', txt, re.M)
            val[tag] = int(m.group(1)) if m else None
    findings = []
    state = {}
    for p in pins:
        u, d = val[('lvl', p, 'U')], val[('lvl', p, 'D')]
        st = {(1, 0): 'F', (1, 1): 'U', (0, 0): 'D'}.get((u, d), 'X')
        state[p] = st
        exp = EXPECT.get(p, 'F')
        if exp != '?' and st != exp:
            names = {'F': 'free (follows the pulls)', 'U': 'held high', 'D': 'held low', 'X': '%s/%s under pull-up/down' % (u, d)}
            findings.append('LEVEL  %-5s pin %-3d %-13s reads %s, netlist says %s' % (
                p, LQFP100.index(p) + 1, WHAT.get(p, 'no net'), names[st],
                {'F': 'nothing should hold it', 'U': 'a pull-up resistor', 'D': 'a pull-down resistor'}[exp]))
    tested = 0
    for a, b, how in pairs:
        if not how:
            continue
        drv, rd = how
        lo, hi = val.get(('br', a, b, 0)), val.get(('br', a, b, 1))
        follows_low = lo == 0 and state[rd] != 'D'           # neighbour low under its pull-up
        follows_high = hi == 1 and state[rd] != 'U'          # neighbour high under its pull-down
        usable = (state[rd] != 'D') or (hi is not None and state[rd] != 'U')
        tested += usable
        if follows_low or follows_high:
            findings.append('BRIDGE %s (pin %d, %s) <-> %s (pin %d, %s): %s follows %s' % (
                a, LQFP100.index(a) + 1, WHAT.get(a, 'no net'), b, LQFP100.index(b) + 1, WHAT.get(b, 'no net'), rd, drv))
    return dict(pins=len(pins), state=state, pairs=len(pairs), tested=tested, findings=findings, steps=len(steps),
                untested=[(a, b) for a, b, how in pairs if not how])


class Sim:
    """Board model for the self-test: pins keep their level when floating, the first read after a
    pull change returns the old level (as the real `gpio read` does), plus injected faults."""

    def __init__(self, bridges=(), stuck=None, missing=()):
        self.drive, self.pull, self.level, self.lastcfg = {}, {}, {}, {}
        self.bridges, self.stuck, self.missing = [set(b) for b in bridges], stuck or {}, set(missing)

    def node(self, p):
        return next((b for b in self.bridges if p in b), {p})

    def solve(self, p):
        n = self.node(p)
        for q in n:
            if q in self.stuck:
                return self.stuck[q]
        for q in n:
            if self.drive.get(q) is not None:
                return self.drive[q]
        for q in n:
            e = EXPECT.get(q)
            if e in ('U', 'D') and q not in self.missing:
                return 1 if e == 'U' else 0
        for q in n:
            if self.pull.get(q):
                return 1 if self.pull[q] == 'PULLUP' else 0
        return self.level.get(p, 0)

    def __call__(self, cmds, echo=False):
        out = []
        for c in cmds:
            t = c.split()
            p = 'P' + t[2]
            if t[1] == 'write':
                self.drive[p] = int(t[3]); self.pull[p] = None; out.append((c, 'OK'))
                self.level[p] = self.solve(p)
            else:
                pull = t[3] if t[3] in ('PULLUP', 'PULLDOWN') else None
                old = self.level.get(p, 0)
                fresh = (self.lastcfg.get(p) != ('in', pull))
                self.drive[p] = None; self.pull[p] = pull; self.lastcfg[p] = ('in', pull)
                new = self.solve(p)
                self.level[p] = new
                out.append((c, '%d OK' % (old if fresh and self.drive.get(p) is None and not self._held(p) else new)))
            if t[1] == 'write':
                self.lastcfg[p] = ('out', None)
        return out

    def _held(self, p):
        n = self.node(p)
        return any(q in self.stuck or self.drive.get(q) is not None or (EXPECT.get(q) in ('U', 'D') and q not in self.missing) for q in n)


def selftest():
    ok = True
    for name, sim, want in (
            ('clean board', Sim(), []),
            ('bridge PE7-PE8', Sim(bridges=[('PE7', 'PE8')]), ['BRIDGE PE7']),
            ('bridge PA5-PA6 (read-only side)', Sim(bridges=[('PA5', 'PA6')]), ['BRIDGE PA5']),
            ('bridge PB9-PE0 (pull-up line)', Sim(bridges=[('PB9', 'PE0')]), ['BRIDGE PB9', 'LEVEL  PE0']),
            ('PC9 shorted to GND', Sim(stuck={'PC9': 0}), ['LEVEL  PC9']),
            ('PD5 shorted to 3V3', Sim(stuck={'PD5': 1}), ['LEVEL  PD5']),
            ('SD CMD pull-up missing', Sim(missing=['PD2']), ['LEVEL  PD2'])):
        f = scan(sim)['findings']
        good = len(f) == len(want) and all(any(x.startswith(wn) for x in f) for wn in want)
        ok &= good
        print('%-4s %-34s -> %s' % ('ok' if good else 'BAD', name, f if f else 'no findings'))
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main():
    if '--selftest' in sys.argv:
        raise SystemExit(selftest())
    import mavsh
    out = scan(mavsh.run)
    print('%d pins read, %d neighbour pairs driven (%d NSH commands)' % (out['pins'], out['tested'], out['steps']))
    by = {}
    for p, st in out['state'].items():
        by.setdefault(st, []).append(p)
    for st, label in (('U', 'held high'), ('D', 'held low'), ('F', 'free'), ('X', 'odd')):
        if by.get(st):
            print('  %-9s %s' % (label + ':', ' '.join(by[st])))
    print('not testable as a pair (both read-only): %s' % (', '.join('%s-%s' % x for x in out['untested']) or 'none'))
    print('FINDINGS: %d' % len(out['findings']))
    for f in out['findings']:
        print('  ' + f)


if __name__ == '__main__':
    main()
