#!/usr/bin/env python3
"""Acceptance test for the five on-board sensors of AO-Horizon Rev A, through PX4 itself.

It asks the running PX4 (MAVLink shell on USB) for what each sensor driver publishes and gives one
verdict per part:

    IMU1  U401 ICM-45686 (SPI1)      IMU2  U402 ICM-45686 (SPI4)
    BARO1 U501 ICP-20100 (I2C2 0x63) BARO2 U502 BMP581 (I2C2 0x46)   MAG U503 IST8310 (I2C2 0x0C)

A part passes when PX4 sees it, its data are fresh and changing, the values are physically sensible
(gravity about 9.81 m/s2, no rotation, room pressure, earth-size magnetic field), its error counter
does not move, and it publishes at a sensible rate. The two IMUs and the two barometers are also
compared with each other.

  python3 tools/sensor_test.py             # board flat on the table, top side up, NOT moving (~25 s)
  python3 tools/sensor_test.py --watch 60  # keep checking for 60 s while you tap / flex the board:
                                           # reports any sensor that drops out (marginal joint)
  python3 tools/sensor_test.py --diagnose  # like the plain test; for parts that fail it then probes the
                                           # wires directly (tools/bitbang_probe.py) and reboots the board
  python3 tools/sensor_test.py --selftest  # no board needed: checks the parser and the verdict logic

Read-only for the board (nothing is written to flash or parameters). Wait about 15 s after plugging
USB in before running it. Exit code 0 only when all five parts pass.

Note on `listener`: the plain form (no -i / -n) is used on purpose. With -i or -n the command polls
stdin and quits on any character, and it did not deliver in the SITL check (2026-12-22).
"""
import datetime, math, os, re, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

G = 9.80665
TOPICS = ('sensor_accel', 'sensor_gyro', 'sensor_baro', 'sensor_mag')
ROUNDS = 5                       # samples per topic before the pause
PARTS = [
    dict(key='IMU1', ref='U401', chip='ICM-45686', kind='imu', where='SPI1', driver='icm45686'),
    dict(key='IMU2', ref='U402', chip='ICM-45686', kind='imu', where='SPI4', driver='icm45686'),
    dict(key='BARO1', ref='U501', chip='ICP-20100', kind='baro', where='I2C2 0x63', driver='icp201xx'),
    dict(key='BARO2', ref='U502', chip='BMP581', kind='baro', where='I2C2 0x46', driver='bmp581'),
    dict(key='MAG', ref='U503', chip='IST8310', kind='mag', where='I2C2 0x0C', driver='ist8310'),
]
# limits (board at rest, uncalibrated sensors)
ACC_FAIL, ACC_WARN = 1.0, 0.5            # | |a| - g |  m/s2
GYRO_FAIL = 0.10                         # rad/s
TEMP_RANGE = (5.0, 75.0)                 # deg C
BARO_RANGE = (85000.0, 108000.0)         # Pa
MAG_WARN, MAG_SATURATED = (0.2, 0.8), 15.0     # gauss (IST8310 full scale is 16)
AGE_FAIL = {'imu': 0.5, 'baro': 1.0, 'mag': 1.0}   # s since the last sample
RATE_MIN = {'sensor_accel': 100, 'sensor_gyro': 100, 'sensor_baro': 5, 'sensor_mag': 5}   # Hz
IMU_ANGLE_WARN, BARO_DIFF_WARN = 10.0, 300.0      # deg, Pa


# ---------------------------------------------------------------- parsing
def clean(text):
    return re.sub(r'\x1b\[[0-9;]*[A-Za-z]', '', text).replace('\r', '')


def parse_listener(text):
    """{instance: {field: raw text}} from the output of a plain `listener <topic>`."""
    out, cur, seen_topic = {}, None, False
    for line in clean(text).split('\n'):
        s = line.strip()
        if s.startswith('TOPIC:'):
            seen_topic, cur = True, 0
            continue
        m = re.match(r'^Instance (\d+):', s)
        if m:
            cur = int(m.group(1))
            continue
        if not seen_topic or cur is None:
            continue
        if s.startswith(('nsh>', 'pxh>')):
            break
        m = re.match(r'^\s+(\w+): (.*)$', line)
        if m:
            out.setdefault(cur, {})[m.group(1)] = m.group(2).strip()
    return out


def num(raw):
    try:
        return float(raw.split()[0])
    except (ValueError, IndexError, AttributeError):
        return float('nan')


def device(raw):
    m = re.search(r'([A-Z0-9]+):(\d+) \(0x([0-9A-Fa-f]+)\)', raw or '')
    return (m.group(1), int(m.group(2)), int(m.group(3), 16)) if m else None


def age(raw):
    m = re.search(r'\(([-\d.]+) seconds ago\)', raw or '')
    return float(m.group(1)) if m else float('nan')


def which_part(topic, dev):
    if not dev:
        return None
    bus, n, addr = dev
    if topic in ('sensor_accel', 'sensor_gyro') and bus == 'SPI':
        return {1: 'IMU1', 4: 'IMU2'}.get(n)
    if topic == 'sensor_baro' and bus == 'I2C' and n == 2:
        return {0x63: 'BARO1', 0x64: 'BARO1', 0x46: 'BARO2', 0x47: 'BARO2'}.get(addr)
    if topic == 'sensor_mag' and bus == 'I2C' and n == 2 and 0x0C <= addr <= 0x0F:
        return 'MAG'
    return None


def parse_rates(text):
    rates = {}
    for line in clean(text).split('\n'):
        m = re.match(r'^\s*(sensor_\w+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s*$', line)
        if m:
            rates[(m.group(1), int(m.group(2)))] = int(m.group(4))
    return rates


def parse_preflight(dmesg_text):
    """Reasons of the most recent preflight failure in the console log (PX4 prints the reasons there,
    not on the shell; the log is a 4 kB ring, so only the last block is taken)."""
    last, block = [], []
    for line in clean(dmesg_text).split('\n'):
        m = re.search(r'Preflight Fail: (.+?)\s*$', line)
        if m:
            block.append(m.group(1))
        elif block:
            last, block = block, []
    return block or last


# ---------------------------------------------------------------- collection
def collect(run):
    """Run the command set once; return data[topic][part or ('other', dev)] = list of samples,
    rates, driver status text, preflight lines, and the raw transcript."""
    cmds = []
    for _ in range(ROUNDS):
        cmds += ['listener ' + t for t in TOPICS]
    cmds += ['uorb top -1 sensor_']
    drivers = sorted({p['driver'] for p in PARTS})
    cmds += [d + ' status' for d in drivers]
    cmds += ['commander check', 'sleep 1', 'dmesg', 'sleep 2']
    cmds += ['listener ' + t for t in TOPICS]              # last round: error counters and freshness
    res = run(cmds, echo=False)
    data = {t: {} for t in TOPICS}
    inst_of = {}
    rates, status, preflight, pf_state = {}, {}, [], '?'
    for cmd, text in res:
        if cmd.startswith('listener '):
            t = cmd.split()[1]
            for inst, f in parse_listener(text).items():
                dev = device(f.get('device_id'))
                part = which_part(t, dev) or ('other', dev)
                data[t].setdefault(part, []).append(f)
                inst_of[(t, part)] = inst
        elif cmd.startswith('uorb top'):
            rates = parse_rates(text)
        elif cmd.endswith(' status'):
            status[cmd.split()[0]] = clean(text)
        elif cmd == 'commander check':
            m = re.search(r'Preflight check: (\w+)', clean(text))
            pf_state = m.group(1) if m else '?'
        elif cmd == 'dmesg':
            preflight = parse_preflight(text)
    raw = '\n'.join('$ %s\n%s' % (c, clean(t)) for c, t in res)
    return dict(data=data, inst=inst_of, rates=rates, status=status, preflight=preflight, pf_state=pf_state, raw=raw)


# ---------------------------------------------------------------- verdicts
def vec(sample):
    return [num(sample.get(a)) for a in ('x', 'y', 'z')]


def norm(v):
    return math.sqrt(sum(c * c for c in v))


def mean_vec(samples):
    vs = [vec(s) for s in samples]
    return [sum(v[i] for v in vs) / len(vs) for i in range(3)]


def common(samples, kind, topic, c, problems, warns):
    """Checks every topic shares: errors, freshness, rate, changing data."""
    errs = [num(s.get('error_count')) for s in samples]
    if errs[-1] > errs[0]:
        problems.append('error counter rising (%d -> %d): unstable contact?' % (errs[0], errs[-1]))
    elif errs[-1] > 0:
        warns.append('%d errors since boot' % errs[-1])
    a = age(samples[-1].get('timestamp'))
    if not a <= AGE_FAIL[kind]:
        problems.append('%s stopped publishing (last sample %.1f s old)' % (topic, a))
    part = [p for p, lst in c['data'][topic].items() if lst is samples][0]
    rate = c['rates'].get((topic, c['inst'].get((topic, part))))
    if rate is not None and rate < RATE_MIN[topic]:
        problems.append('%s only %d Hz' % (topic, rate))
    return rate


def judge(c):
    """-> {key: dict(status, text, notes)}"""
    out = {}
    notes = c.setdefault('notes', [])
    d = c['data']
    for p in PARTS:
        key, kind = p['key'], p['kind']
        problems, warns, facts = [], [], []
        topics = {'imu': ('sensor_accel', 'sensor_gyro'), 'baro': ('sensor_baro',), 'mag': ('sensor_mag',)}[kind]
        missing = [t for t in topics if key not in d[t]]
        if missing:
            st = c['status'].get(p['driver'], '')
            running = ('Running on SPI Bus %s' % p['where'][3:]) in st if kind == 'imu' else \
                      ('Address 0x%s' % p['where'].split('0x')[1]) in st
            why = 'driver runs but publishes nothing' if running else 'PX4 does not see the chip (driver did not start)'
            out[key] = dict(status='FAIL', text=why, mean=None)
            continue
        if kind == 'imu':
            acc, gyr = d['sensor_accel'][key], d['sensor_gyro'][key]
            a, w = mean_vec(acc), mean_vec(gyr)
            an, wn = norm(a), norm(w)
            temp = num(acc[-1].get('temperature'))
            if not abs(an - G) <= ACC_FAIL:
                problems.append('|accel| %.2f m/s2, expected about 9.81' % an)
            elif abs(an - G) > ACC_WARN:
                warns.append('|accel| %.2f m/s2 is far from 9.81' % an)
            if not wn <= GYRO_FAIL:
                problems.append('gyro reads %.3f rad/s (was the board still?)' % wn)
            if not TEMP_RANGE[0] <= temp <= TEMP_RANGE[1]:
                problems.append('temperature %.0f C' % temp)
            if len({tuple(vec(s)) for s in acc}) == 1 or len({tuple(vec(s)) for s in gyr}) == 1:
                problems.append('data frozen: every sample identical')
            if any(num(x) > 0 for s in acc for x in re.findall(r'\d+', s.get('clip_counter', ''))):
                warns.append('accel clipping')
            ra = common(acc, kind, 'sensor_accel', c, problems, warns)
            common(gyr, kind, 'sensor_gyro', c, problems, warns)
            ax = max(range(3), key=lambda i: abs(a[i]))
            grav = '%s%s' % ('-' if a[ax] < 0 else '+', 'XYZ'[ax])
            facts = ['|a| %.2f m/s2' % an, 'gyro %.3f rad/s' % wn, '%.0f C' % temp] + (['%d Hz' % ra] if ra else []) + ['gravity on %s' % grav]
            mean = a
            if grav != '-Z' and not problems:
                notes.append('%s has gravity on %s; flat and top side up it should be -Z. Either the board was not flat, or '
                             'the rotation setting (-R in rc.board_sensors) is wrong: a firmware setting, not a solder fault' % (key, grav))
        elif kind == 'baro':
            s = d['sensor_baro'][key]
            pr = sum(num(x.get('pressure')) for x in s) / len(s)
            temp = num(s[-1].get('temperature'))
            if not BARO_RANGE[0] <= pr <= BARO_RANGE[1]:
                problems.append('pressure %.0f Pa, expected about 100000' % pr)
            if not TEMP_RANGE[0] <= temp <= TEMP_RANGE[1]:
                problems.append('temperature %.0f C' % temp)
            if len({x.get('pressure') for x in s}) == 1:
                warns.append('pressure value never changes')
            rb = common(s, kind, 'sensor_baro', c, problems, warns)
            facts = ['%.0f Pa' % pr, '%.0f C' % temp] + (['%d Hz' % rb] if rb else [])
            mean = pr
        else:
            s = d['sensor_mag'][key]
            m = mean_vec(s)
            mn = norm(m)
            if not 0.0 < mn < MAG_SATURATED:
                problems.append('field reads %.2f gauss (%s)' % (mn, 'all zero: no real data' if mn == 0 else 'saturated'))
            elif not MAG_WARN[0] <= mn <= MAG_WARN[1]:
                warns.append('field %.2f gauss, earth is 0.2 to 0.7 (magnet, buzzer or laptop nearby? move it and repeat)' % mn)
            if len({tuple(vec(x)) for x in s}) == 1:
                warns.append('field value never changes')
            rm = common(s, kind, 'sensor_mag', c, problems, warns)
            facts = ['%.2f gauss' % mn] + (['%d Hz' % rm] if rm else [])
            mean = m
        out[key] = dict(status='FAIL' if problems else ('WARN' if warns else 'PASS'),
                        text='; '.join(problems + warns) if (problems or warns) else '', facts=facts, mean=mean)
    # cross-checks between twins (only when both are alive)
    a1, a2 = out['IMU1'].get('mean'), out['IMU2'].get('mean')
    if a1 and a2 and 'FAIL' not in (out['IMU1']['status'], out['IMU2']['status']):
        cosang = sum(x * y for x, y in zip(a1, a2)) / (norm(a1) * norm(a2))
        ang = math.degrees(math.acos(max(-1.0, min(1.0, cosang))))
        if ang > IMU_ANGLE_WARN:
            for k in ('IMU1', 'IMU2'):
                out[k]['status'] = 'WARN'
                out[k]['text'] = (out[k]['text'] + '; ' if out[k]['text'] else '') + 'the two IMUs disagree on the gravity direction by %.0f deg' % ang
    b1, b2 = out['BARO1'].get('mean'), out['BARO2'].get('mean')
    if b1 and b2 and 'FAIL' not in (out['BARO1']['status'], out['BARO2']['status']) and abs(b1 - b2) > BARO_DIFF_WARN:
        for k in ('BARO1', 'BARO2'):
            out[k]['status'] = 'WARN'
            out[k]['text'] = (out[k]['text'] + '; ' if out[k]['text'] else '') + 'the two barometers differ by %.0f Pa' % abs(b1 - b2)
    return out


def report(c, verdict):
    print('AO-Horizon sensor test  %s  (board flat, top side up, not moving)' % datetime.datetime.now().strftime('%Y-%m-%d %H:%M'))
    for p in PARTS:
        v = verdict[p['key']]
        print('  %-5s %s %-9s %-9s  %-4s  %s' % (p['key'], p['ref'], p['chip'], p['where'], v['status'], ', '.join(v.get('facts') or [])))
        if v['text']:
            print('        -> %s' % v['text'])
    others = sorted({'%s %s' % (t, '%s:%d 0x%02X' % dev if dev else '?') for t in TOPICS for part in c['data'][t]
                     if isinstance(part, tuple) for dev in [part[1]]})
    if others:
        print('  other sensors PX4 sees (external): ' + '; '.join(others))
    n = sum(1 for v in verdict.values() if v['status'] == 'PASS')
    w = sum(1 for v in verdict.values() if v['status'] == 'WARN')
    print('RESULT: %d of 5 pass%s%s' % (n, ', %d with a warning' % w if w else '', '' if n + w == 5 else ', %d FAIL' % (5 - n - w)))
    for note in c.get('notes', []):
        print('note: ' + note)
    print('PX4 preflight check: %s%s' % (c.get('pf_state', '?'), (' -> ' + '; '.join(c['preflight'])) if c['preflight'] and c.get('pf_state') != 'OK' else ''))
    return n == 5


# ---------------------------------------------------------------- modes
INSTALL = 'A Python package is missing (%s). Install it once with:\n    python -m pip install pymavlink pyserial'


def need_board():
    try:
        import mavsh
    except ImportError as e:
        raise SystemExit(INSTALL % e.name)
    if not mavsh.find_port():
        raise SystemExit('Board not found on USB. Plug the USB-C cable in, wait about 15 s, run again.\n'
                         '(Use a data cable, not a charge-only one. Close QGroundControl if it is open.)')
    return mavsh.run


def save_raw(raw, tag):
    os.makedirs(os.path.join(REPO, 'logs'), exist_ok=True)
    path = os.path.join(REPO, 'logs', 'sensor_test_%s_%s.txt' % (tag, datetime.datetime.now().strftime('%Y%m%d_%H%M%S')))
    open(path, 'w', encoding='utf-8', errors='replace').write(raw)
    return path


def watch(run, seconds):
    print('Watching for %d s: tap the board and each sensor lightly, flex it a little. One line per pass.' % seconds)
    t0, first, drops = time.time(), None, {}
    while first is None or time.time() - t0 < seconds:
        res = run(['listener ' + t for t in TOPICS], echo=False)
        now = {}
        for cmd, text in res:
            t = cmd.split()[1]
            for inst, f in parse_listener(text).items():
                part = which_part(t, device(f.get('device_id')))
                if part:
                    now[(part, t)] = (num(f.get('error_count')), age(f.get('timestamp')))
        if first is None:
            first = dict(now)
        cells = []
        for p in PARTS:
            ts = [t for (k, t) in first if k == p['key']]
            if not ts:
                cells.append('%s --' % p['key']); continue
            bad = []
            for t in ts:
                if (p['key'], t) not in now:
                    bad.append('gone')
                else:
                    e, a = now[(p['key'], t)]
                    if e > first[(p['key'], t)][0]:
                        bad.append('errors %d' % e)
                    if not a <= AGE_FAIL[p['kind']]:
                        bad.append('stale %.1fs' % a)
            if bad:
                drops[p['key']] = drops.get(p['key'], 0) + 1
            cells.append('%s %s' % (p['key'], 'ok' if not bad else '<== ' + '/'.join(sorted(set(bad)))))
        print('%4.0f s  %s' % (time.time() - t0, '   '.join(cells)), flush=True)
    seen = [p['key'] for p in PARTS if any(k == p['key'] for k, _ in first)]
    unseen = [p['key'] for p in PARTS if p['key'] not in seen]
    if not seen:
        print('WATCH RESULT: nothing to watch, PX4 sees none of the five sensors')
        return False
    print('WATCH RESULT: %s' % ('no drop-outs on %s' % ', '.join(seen) if not drops else
                                'DROP-OUTS: ' + ', '.join('%s x%d' % kv for kv in sorted(drops.items()))))
    if unseen:
        print('not seen by PX4 at all (-- above): ' + ', '.join(unseen))
    return not drops and not unseen


def diagnose(run, verdict):
    """For the parts PX4 does not see: ask the wires directly (tools/bitbang_probe.py). The sensor
    drivers are stopped first, because a running driver fights the bit-bang on the same pins."""
    failed = [p for p in PARTS if verdict[p['key']]['status'] == 'FAIL']
    if not failed:
        return
    import bitbang_probe as bp
    import mavsh
    print('\n== wire-level check of the failed parts (stops the sensor drivers and takes over their pins;'
          ' the board reboots afterwards)', flush=True)
    try:
        run([d + ' stop' for d in sorted({p['driver'] for p in PARTS})], echo=False)
        i2c_parts = [p for p in PARTS if p['kind'] != 'imu']
        if any(p in failed for p in i2c_parts):
            bb = bp.BB('B10', 'B11')
            addrs = [(int(p['where'].split('0x')[1], 16), p) for p in i2c_parts] + [(0x50, None)]
            for adr, _ in addrs:
                bb.probe(adr, adr)
            bb.raw(bp.r('B10'), 'scl'); bb.raw(bp.r('B11'), 'sda')
            v = bb.run()
            print('I2C2 lines idle: SCL=%s SDA=%s (both must be 1)' % (v.get('scl'), v.get('sda')))
            for adr, p in addrs:
                if p is None:
                    print('  0x%02X (empty address, control)   %s' % (adr, 'silent, as it must be' if v.get(adr) != 0 else
                                                                   'ANSWERS: the probe itself is not trustworthy'))
                    continue
                ans = v.get(adr) == 0
                if p in failed:
                    why = ('answers on the wire, yet PX4 did not start it: reboot and test again; if it repeats the joint is '
                           'marginal or the chip returns a wrong ID' if ans else
                           'silent: a power, GND, SCL or SDA pad of this chip is not joined (or the chip is dead)')
                else:
                    why = 'answers' if ans else 'silent now although PX4 saw it'
                print('  0x%02X %s %-9s %s  %s' % (adr, p['ref'], p['chip'], p['key'].ljust(5), why))
        for p in failed:
            if p['kind'] != 'imu':
                continue
            pins = bp.IMUS[[k for k in bp.IMUS if k.startswith(p['key'])][0]]
            cs = bp.spi_whoami(pins['CS'], pins['SCK'], pins['SDI'], pins['SDO'])
            bits = bp.reads(run(cs + bp.release_all(), echo=False)[:len(cs)])
            byte = None if None in bits else int(''.join(map(str, bits)), 2)
            if byte == 0xE9:
                print('%s %s answers on SPI at wire level (WHO_AM_I 0xE9), yet PX4 did not start it: reboot and test again; '
                      'if it repeats a joint is marginal' % (p['key'], p['ref']))
                continue
            print('%s %s SPI WHO_AM_I = %s (must be 0xE9): no SPI. Is the chip alive over I2C on the same pins?' % (
                p['key'], p['ref'], '?' if byte is None else '0x%02X' % byte), flush=True)
            bp.imu_i2c(p['key'])
            print('   (WHO_AM_I 0xE9 on line 1 = the chip, its power, SCK and SDI pads are good; line 2 then tells about the CS pad)')
    finally:
        sent = True
        try:
            run(['reboot'], echo=False)
        except SystemExit:
            sent = False                     # the board could not be reached at all
        except BaseException:
            pass                             # the port dies while the board resets: expected
        t0 = time.time()
        time.sleep(4)
        while time.time() - t0 < 30 and not mavsh.find_port():
            time.sleep(0.5)
        if not sent:
            print('(could not reach the board to reboot it: unplug USB and plug it in again before the next test)')
        else:
            print('(board rebooted%s; wait 15 s before the next test)' % (
                '' if mavsh.find_port() else ' but is not back on USB yet: unplug it and plug it in again'))


# ---------------------------------------------------------------- self-test
def _block(topic, fields):
    return ' %s\n' % topic + ''.join('    %s: %s\n' % kv for kv in fields)


def _fake(scn):
    """A runner that answers like PX4 would, for a scenario dict of tweaks."""
    state = {'n': {t: 0 for t in TOPICS}}

    def sample(topic, key, k):
        last = k >= ROUNDS
        j = 0.001 * k
        ageS = scn.get('stale', {}).get(key, 0.002) if last else 0.002
        err = scn.get('errors', {}).get(key, 0) * k
        ts = ('timestamp', '%d (%.6f seconds ago)' % (1000000 + k, ageS))
        tss = ('timestamp_sample', '%d (120 us before timestamp)' % (999880 + k))
        dev = {'IMU1': 'Type: 0x4D, SPI:1 (0x00)', 'IMU2': 'Type: 0x4D, SPI:4 (0x00)', 'BARO1': 'Type: 0x56, I2C:2 (0x63)',
               'BARO2': 'Type: 0xAB, I2C:2 (0x46)', 'MAG': 'Type: 0x06, I2C:2 (0x0C)'}[key]
        did = ('device_id', '5046282 (%s)' % dev)
        fr = key in scn.get('frozen', ())
        if topic == 'sensor_accel':
            g = scn.get('gravity', {}).get(key, (0.05, -0.03, -9.79))
            v = g if fr else (g[0] + j, g[1] - j, g[2] + j)
            return [ts, tss, did, ('x', '%.5f' % v[0]), ('y', '%.5f' % v[1]), ('z', '%.5f' % v[2]), ('temperature', '36.50000'),
                    ('error_count', str(err)), ('clip_counter', '[0, 0, 0]'), ('samples', '2')]
        if topic == 'sensor_gyro':
            v = (0.001, -0.002, 0.0005) if fr else (0.001 + j, -0.002 + j, 0.0005 - j)
            return [ts, tss, did, ('x', '%.5f' % v[0]), ('y', '%.5f' % v[1]), ('z', '%.5f' % v[2]), ('temperature', '36.50000'),
                    ('error_count', str(err)), ('clip_counter', '[0, 0, 0]'), ('samples', '2')]
        if topic == 'sensor_baro':
            pr = scn.get('pressure', {}).get(key, 100850.0) + 3 * k
            return [ts, tss, did, ('pressure', '%.5f' % pr), ('temperature', '35.20000'), ('error_count', str(err))]
        m0 = scn.get('mag', (0.21, 0.02, -0.36))
        mj = 0.0 if fr else j
        return [ts, tss, did, ('x', '%.5f' % (m0[0] + mj)), ('y', '%.5f' % (m0[1] - mj)), ('z', '%.5f' % (m0[2] + mj)),
                ('temperature', 'nan'), ('error_count', str(err))]

    def run(cmds, echo=False):
        res = []
        for c in cmds:
            if c.startswith('listener '):
                t = c.split()[1]
                k = state['n'][t]; state['n'][t] += 1
                keys = [p['key'] for p in PARTS if t in {'imu': ('sensor_accel', 'sensor_gyro'), 'baro': ('sensor_baro',), 'mag': ('sensor_mag',)}[p['kind']]
                        and p['key'] not in scn.get('absent', ())]
                if not keys:
                    body = 'never published\n'
                elif len(keys) == 1:
                    body = '\nTOPIC: %s\n' % t + _block(t, sample(t, keys[0], k))
                else:
                    body = '\nTOPIC: %s %d instances\n' % (t, len(keys)) + ''.join(
                        '\nInstance %d:\n' % i + _block(t, sample(t, key, k)) for i, key in enumerate(keys))
                res.append((c, '%s\n%snsh> \x1b[K' % (c, body)))
            elif c.startswith('uorb top'):
                rows = '\x1b[2J\n\x1b[Kupdate: 1s, topics: 90\n\x1b[KTOPIC NAME   INST #SUB RATE #Q SIZE\n'
                for t, r_ in (('sensor_accel', 800), ('sensor_gyro', 800), ('sensor_baro', 50), ('sensor_mag', 50)):
                    for i in range(2):
                        rows += '\x1b[K%-28s %2i %4i %4i %2i %4i \n' % (t, i, 3, scn.get('rate', {}).get(t, r_), 8, 48)
                res.append((c, c + '\n' + rows + 'nsh> '))
            elif c.endswith(' status'):
                res.append((c, c + '\nINFO  [SPI_I2C] Not running\nnsh> '))
            elif c == 'commander check':
                res.append((c, c + '\nINFO  [commander] Preflight check: FAILED\nnsh> '))
            elif c == 'dmesg':
                res.append((c, c + '\nWARN  [health_and_arming_checks] Preflight Fail: old line\nINFO  [x] y\n'
                               'WARN  [health_and_arming_checks] Preflight Fail: Missing FMU SD Card\nnsh> '))
            else:
                res.append((c, c + '\nnsh> '))
        return res
    return run


def selftest():
    ok = True
    real = os.path.join(HERE, 'testdata', 'sitl_sih_listener.txt')
    if os.path.exists(real):                      # real PX4 v1.16.2 output (SITL), split per command
        txt = clean(open(real, encoding='utf-8', errors='replace').read())
        got = {}
        for chunk in txt.split('\nTOPIC: ')[1:]:
            name = chunk.split()[0]
            got.setdefault(name, parse_listener('TOPIC: ' + chunk))
        a = got.get('sensor_accel', {}).get(0, {})
        b = got.get('sensor_baro', {}).get(0, {})
        m = got.get('sensor_mag', {}).get(0, {})
        good = (abs(norm(vec(a)) - G) < 0.5 and device(a.get('device_id')) == ('SIMULATION', 1, 1) and age(a.get('timestamp')) < 1
                and 90000 < num(b.get('pressure')) < 105000 and 0.2 < norm(vec(m)) < 0.8 and math.isnan(num(m.get('temperature'))))
        rates = parse_rates(txt)
        good &= rates.get(('sensor_accel', 0)) == 250 and rates.get(('sensor_baro', 0)) == 20
        ok &= good
        print('%-4s parser on real PX4 output (SITL capture): |a| %.2f, %.0f Pa, %.2f G, accel %s Hz' % (
            'ok' if good else 'BAD', norm(vec(a)), num(b.get('pressure')), norm(vec(m)), rates.get(('sensor_accel', 0))))
    else:
        print('skip parser check on real output: %s missing' % real)
    real = os.path.join(HERE, 'testdata', 'ao_horizon_dmesg_nosensors.txt')
    if os.path.exists(real):                      # real console log of Rev A before the rework
        got = parse_preflight(open(real, encoding='utf-8', errors='replace').read())
        want = ['Accel Sensor 0 missing', 'barometer 0 missing', 'ekf2 missing data', 'Gyro Sensor 0 missing',
                'Found 0 compass (required: 1)', 'Missing FMU SD Card']
        ok &= got == want
        print('%-4s preflight reasons from the real board console: %d lines' % ('ok' if got == want else 'BAD', len(got)))
    c = collect(_fake({}))
    good = c['pf_state'] == 'FAILED' and c['preflight'] == ['Missing FMU SD Card']
    ok &= good
    print('%-4s preflight: only the newest block of reasons is used' % ('ok' if good else 'BAD'))
    import contextlib, io
    for name, scn, want in (('watch: healthy board', {}, True), ('watch: nothing seen', dict(absent=[p['key'] for p in PARTS]), False),
                            ('watch: BARO1 errors rising', dict(errors={'BARO1': 2}), False),
                            ('watch: IMU2 never seen', dict(absent=('IMU2',)), False)):
        with contextlib.redirect_stdout(io.StringIO()):
            got = watch(_fake(scn), 0.05)
        ok &= got == want
        print('%-4s %-28s -> %s' % ('ok' if got == want else 'BAD', name, 'clean' if got else 'reported'))
    P, W, F = 'PASS', 'WARN', 'FAIL'
    cases = [
        ('all five healthy', {}, dict(IMU1=P, IMU2=P, BARO1=P, BARO2=P, MAG=P)),
        ('IMU1 not seen', dict(absent=('IMU1',)), dict(IMU1=F, IMU2=P, BARO1=P, BARO2=P, MAG=P)),
        ('nothing seen at all', dict(absent=('IMU1', 'IMU2', 'BARO1', 'BARO2', 'MAG')), dict(IMU1=F, IMU2=F, BARO1=F, BARO2=F, MAG=F)),
        ('only BARO2 + MAG seen', dict(absent=('IMU1', 'IMU2', 'BARO1')), dict(IMU1=F, IMU2=F, BARO1=F, BARO2=P, MAG=P)),
        ('BARO1 error counter rising', dict(errors={'BARO1': 2}), dict(IMU1=P, IMU2=P, BARO1=F, BARO2=P, MAG=P)),
        ('MAG stopped publishing', dict(stale={'MAG': 3.2}), dict(IMU1=P, IMU2=P, BARO1=P, BARO2=P, MAG=F)),
        ('IMU2 data frozen', dict(frozen=('IMU2',)), dict(IMU1=P, IMU2=F, BARO1=P, BARO2=P, MAG=P)),
        ('IMU2 reads 5 m/s2', dict(gravity={'IMU2': (0.0, 0.0, -5.0)}), dict(IMU1=P, IMU2=F, BARO1=P, BARO2=P, MAG=P)),
        ('IMUs disagree on gravity', dict(gravity={'IMU2': (9.79, 0.0, 0.1)}), dict(IMU1=W, IMU2=W, BARO1=P, BARO2=P, MAG=P)),
        ('barometers 800 Pa apart', dict(pressure={'BARO2': 101650.0}), dict(IMU1=P, IMU2=P, BARO1=W, BARO2=W, MAG=P)),
        ('BARO1 reads 30 kPa', dict(pressure={'BARO1': 30000.0}), dict(IMU1=P, IMU2=P, BARO1=F, BARO2=P, MAG=P)),
        ('accel only 20 Hz', dict(rate={'sensor_accel': 20}), dict(IMU1=F, IMU2=F, BARO1=P, BARO2=P, MAG=P)),
        ('compass next to a magnet', dict(mag=(2.5, 0.3, -1.0)), dict(IMU1=P, IMU2=P, BARO1=P, BARO2=P, MAG=W)),
        ('compass reads all zero', dict(mag=(0.0, 0.0, 0.0), frozen=('MAG',)), dict(IMU1=P, IMU2=P, BARO1=P, BARO2=P, MAG=F)),
    ]
    for name, scn, want in cases:
        v = judge(collect(_fake(scn)))
        got = {k: v[k]['status'] for k in want}
        good = got == want
        ok &= good
        print('%-4s %-28s -> %s' % ('ok' if good else 'BAD', name, ' '.join('%s=%s' % kv for kv in got.items())))
        if not good:
            print('       wanted ' + ' '.join('%s=%s' % kv for kv in want.items()))
            for k in want:
                if v[k]['text']:
                    print('       %s: %s' % (k, v[k]['text']))
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main():
    try:
        sys.stdout.reconfigure(errors='replace')      # never die on a console that lacks a character
    except AttributeError:
        pass
    if '--selftest' in sys.argv:
        raise SystemExit(selftest())
    run = need_board()
    if '--watch' in sys.argv:
        i = sys.argv.index('--watch')
        raise SystemExit(0 if watch(run, float(sys.argv[i + 1]) if len(sys.argv) > i + 1 else 60) else 1)
    c = collect(run)
    path = save_raw(c['raw'], 'run')
    verdict = judge(c)
    allpass = report(c, verdict)
    print('raw PX4 output saved: %s' % path)
    if not allpass and '--diagnose' not in sys.argv:
        print('For the parts that fail, run:  %s tools/sensor_test.py --diagnose' % ('python' if os.name == 'nt' else 'python3'))
    if '--diagnose' in sys.argv:
        diagnose(run, verdict)
    raise SystemExit(0 if allpass else 1)


if __name__ == '__main__':
    main()
