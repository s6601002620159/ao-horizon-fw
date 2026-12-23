#!/usr/bin/env python3
"""End-to-end check of the sensor tools without hardware: every case starts tools/fake_board.py
(a simulated AO-Horizon speaking real MAVLink) and runs the real command line against it, the way
the technician does. Meant for the self-test workflow on Linux, Windows and macOS; runs anywhere.

  python tools/e2e_sim.py            all cases (about 2 minutes)
  python tools/e2e_sim.py -v         also print the full output of every case

Covers the transport (TCP everywhere; a pseudo serial port through pyserial on Linux/macOS), the
shell framing, all three modes of sensor_test.py including --diagnose with its reboot, the plain
messages for "no board", "port cannot be opened" and "board does not answer", port detection by
USB id, and output on a Thai Windows console (cp874). Not covered: the USB serial driver itself.
"""
import os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
PY = sys.executable
VERBOSE = '-v' in sys.argv
ENV = dict(os.environ, PYTHONIOENCODING='cp874', PYTHONUNBUFFERED='1')   # a Thai Windows console
results = []


class Fake:
    def __init__(self, scenario, pty=False):
        self.p = subprocess.Popen([PY, os.path.join(HERE, 'fake_board.py'), '--pty' if pty else '--tcp', '--scenario', scenario],
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        line = self.p.stdout.readline().strip()
        if not line.startswith('READY '):
            raise SystemExit('fake board did not start: %r %s' % (line, self.p.stdout.read()))
        self.port = line.split(' ', 1)[1]

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.p.kill()
        self.p.wait()
        self.p.stdout.close()


def tool(script, args, port=None, timeout=300):
    env = dict(ENV)
    env.pop('PORT', None)
    if port:
        env['PORT'] = port
    t0 = time.time()
    r = subprocess.run([PY, os.path.join(HERE, script)] + args, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       timeout=timeout, encoding='cp874', errors='replace')
    return r.returncode, r.stdout, time.time() - t0


def check(name, code, out, secs, want_code, must=(), must_not=()):
    problems = []
    if (code == 0) != (want_code == 0):
        problems.append('exit code %s, wanted %s' % (code, 'zero' if want_code == 0 else 'non-zero'))
    problems += ['missing: %r' % m for m in must if m not in out]
    problems += ['unexpected: %r' % m for m in must_not if m in out]
    if 'Traceback' in out:
        problems.append('Python traceback in the output')
    ok = not problems
    results.append(ok)
    print('%-4s %-46s %5.1f s' % ('ok' if ok else 'BAD', name, secs), flush=True)
    for p in problems:
        print('       ' + p)
    if VERBOSE or not ok:
        print('\n'.join('     | ' + line for line in out.rstrip().split('\n')), flush=True)


def part(out, key):
    """The verdict of one part in a sensor_test report."""
    for line in out.split('\n'):
        w = line.split()
        if len(w) >= 5 and w[0] == key:
            return next((x for x in w if x in ('PASS', 'WARN', 'FAIL')), '?')
    return 'absent'


def verdicts(out):
    return ' '.join('%s=%s' % (k, part(out, k)) for k in ('IMU1', 'IMU2', 'BARO1', 'BARO2', 'MAG'))


def mean_of(out, chip, qty):
    """The mean column of one row in a sensor_link.py test report."""
    for line in out.split('\n'):
        w = line.split()
        if len(w) >= 4 and w[0] == chip and w[1] == qty:
            try:
                return float(w[3])
            except ValueError:
                pass
    return float('nan')


def near(name, got, want, tol):
    ok = abs(got - want) <= tol                       # False for nan as well
    results.append(ok)
    print('%-4s %-46s %s (expected %s +/- %s)' % ('ok' if ok else 'BAD', name, got, want, tol), flush=True)


def bench_cases():
    """The sensor bench backend (tools/sensor_link.py) from its command line, against numbers the
    simulated board is known to produce (fake_board.py: IMU, BARO_HPA, the 90 degree turn)."""
    import shutil, tempfile
    out = tempfile.mkdtemp(prefix='bench_e2e_')
    o = ['--out', out]
    try:
        with Fake('healthy') as f:
            c, t, s = tool('sensor_link.py', ['status'], f.port)
            check('bench: status of a healthy board', c, t, s, 0, ['set zero stored: mag=no  gyro=no  accel=no  level=no  airspeed=no', 'GPS=no  compass=no'], ['NOT SEEN'])
            c, t, s = tool('sensor_link.py', ['test', 'gyro', '--secs', '3', '--qty', 'x', '--ref', '0', '--cond', 'before'] + o, f.port)
            check('bench: gyro test before set zero', c, t, s, 0, ['saved:'])
            near('       IMU1 zero-rate x = raw bias 0.0052 rad/s', mean_of(t, 'IMU1', 'x'), 0.29794, 0.002)
            near('       IMU2 zero-rate x = raw bias -0.0040 rad/s', mean_of(t, 'IMU2', 'x'), -0.22918, 0.002)
            c, t, s = tool('sensor_link.py', ['cal', 'gyro'] + o, f.port)
            check('bench: set zero gyro', c, t, s, 0, ['done:', 'CAL_GYRO0_XOFF: 0 -> 0.0052', 'CAL_GYRO1_ZOFF: 0 -> -0.0018', 'old values saved'])
            c, t, s = tool('sensor_link.py', ['test', 'gyro', '--secs', '3', '--qty', 'x', '--ref', '0', '--cond', 'after'] + o, f.port)
            near('       IMU1 zero-rate x after set zero', mean_of(t, 'IMU1', 'x'), 0.0, 0.002)
            near('       IMU1 raw x is still the bias', mean_of(t, 'IMU1', 'raw_x'), 0.29794, 0.002)
            for kind in ('mag', 'accel', 'level'):
                c, t, s = tool('sensor_link.py', ['cal', kind] + o, f.port)
                check('bench: set zero %s' % kind, c, t, s, 0, ['done:'], ['failed:'])
            c, t, s = tool('sensor_link.py', ['status'], f.port)
            check('bench: the board now holds all four', c, t, s, 0, ['mag=stored  gyro=stored  accel=stored  level=stored'])
            c, t, s = tool('sensor_link.py', ['test', 'accel', '--secs', '3', '--qty', 'roll', '--ref', '0'] + o, f.port)
            near('       accel |a| is one g after set zero', mean_of(t, 'IMU1', 'norm'), 9.80671, 0.002)
            near('       accel roll is level after set zero', mean_of(t, 'IMU2', 'roll'), 0.0, 0.05)
            c, t, s = tool('sensor_link.py', ['test', 'baro', '--secs', '3', '--qty', 'p', '--ref', '1008.5'] + o, f.port)
            near('       BARO1 pressure', mean_of(t, 'BARO1', 'p'), 1008.50, 0.02)
            near('       BARO2 pressure', mean_of(t, 'BARO2', 'p'), 1008.62, 0.02)
            near('       BARO1 - BARO2', mean_of(t, 'DIFF', 'dp'), -12.0, 3.0)
            c, t, s = tool('sensor_link.py', ['turn', '--secs', '7', '--qty', 'angle_z', '--ref', '90'] + o, f.port)
            check('bench: rotation test', c, t, s, 0, ['saved:'], ['NOT subtracted'])
            near('       at-rest rate found before the turn', mean_of(t, 'PX4', 'still_z'), 0.0, 0.01)
            near('       a 90 degree turn, gyro integrated', mean_of(t, 'PX4', 'angle_z'), 90.0, 0.5)
            near('       the same turn, EKF yaw', mean_of(t, 'EKF', 'd_yaw'), 90.0, 0.5)
        rows = open(os.path.join(out, 'results.csv'), encoding='utf-8-sig').read().split('\n')
        ok = rows[0].startswith('time,test_no,sensor,chip,quantity') and len(rows) > 40 and len([n for n in os.listdir(out) if n.startswith('params_backup_')]) >= 1
        try:
            import matplotlib  # noqa: F401
            ok &= len(os.listdir(os.path.join(out, 'plots'))) == 5      # counted before the external cases add theirs
        except ImportError:
            print('     (matplotlib is not installed here: no PNG files expected)')
        results.append(ok)
        print('%-4s %-46s %d lines in results.csv' % ('ok' if ok else 'BAD', 'bench: result files', len(rows)), flush=True)
        with Fake('external') as f:                        # GPS + compass + power module plugged in; airspeed and lidar drivers off
            c, t, s = tool('sensor_link.py', ['status'], f.port)
            check('bench: external sensors are listed', c, t, s, 0,
                  ['GPS=seen  compass=seen  airspeed=no  rangefinder=no  power=no', 'SENS_EN_INA226=0  SENS_EN_INA228=1  SENS_EN_MS4525DO=0  SENS_TFMINI_CFG=0'])
            c, t, s = tool('sensor_link.py', ['ports'], f.port)
            check('bench: the ports say what is wired although no driver runs', c, t, s, 0,
                  ['115200 baud', '0x0E', '0x28 airspeed MS4525DO', '0x41 power module INA226', 'SENS_TFMINI_CFG = 0'])
            c, t, s = tool('sensor_link.py', ['test', 'gps', '--secs', '4', '--qty', 'north', '--ref', '0'] + o, f.port)
            near('       GPS latitude', mean_of(t, 'GPS', 'lat'), 13.75, 0.00001)
            near('       GPS altitude', mean_of(t, 'GPS', 'alt'), 12.5, 0.6)
            near('       GPS satellites', mean_of(t, 'GPS', 'sats'), 14.0, 0.01)
            near('       GPS accuracy from uORB', mean_of(t, 'GPS', 'eph'), 0.9, 0.001)
            c, t, s = tool('sensor_link.py', ['test', 'mag', '--secs', '3', '--qty', 'heading'] + o, f.port)
            near('       external compass |B| raw', mean_of(t, 'EXT', 'B_raw'), 0.4277, 0.004)
            for page in ('airspeed', 'range', 'power'):
                c, t, s = tool('sensor_link.py', ['enable', page] + o, f.port)
                check('bench: enable the %s driver (reboot)' % page, c, t, s, 0, ['saved, board rebooting'], ['EOF on TCP'])
                time.sleep(3.0)
            c, t, s = tool('sensor_link.py', ['status'], f.port)
            check('bench: the three drivers run after the reboot', c, t, s, 0,
                  ['airspeed=seen  rangefinder=seen  power=seen', 'SENS_EN_INA226=1  SENS_EN_INA228=0  SENS_EN_MS4525DO=1  SENS_TFMINI_CFG=103'])
            c, t, s = tool('sensor_link.py', ['test', 'power', '--secs', '3', '--qty', 'v', '--ref', '16.05'] + o, f.port)
            near('       power module volts', mean_of(t, 'PM', 'v'), 16.05, 0.01)
            near('       power module amps', mean_of(t, 'PM', 'i'), 0.42, 0.02)
            c, t, s = tool('sensor_link.py', ['test', 'range', '--secs', '3', '--qty', 'dist', '--ref', '1.234'] + o, f.port)
            near('       lidar distance', mean_of(t, 'LIDAR', 'dist'), 1.234, 0.004)
            c, t, s = tool('sensor_link.py', ['test', 'airspeed', '--secs', '3', '--qty', 'dp', '--ref', '0'] + o, f.port)
            near('       pitot at rest before set zero', mean_of(t, 'ASPD', 'dp'), 12.3, 0.5)
            c, t, s = tool('sensor_link.py', ['cal', 'airspeed'] + o, f.port)
            check('bench: set zero airspeed', c, t, s, 0, ['done:', 'SENS_DPRES_OFF: 0 -> 12.3'], ['failed:'])
            c, t, s = tool('sensor_link.py', ['test', 'airspeed', '--secs', '3', '--qty', 'dp', '--ref', '0'] + o, f.port)
            near('       pitot at rest after set zero', mean_of(t, 'ASPD', 'dp'), 0.0, 0.5)
            near('       raw value unchanged', mean_of(t, 'ASPD', 'dp_raw'), 12.3, 0.5)
        with Fake('blank') as f:
            c, t, s = tool('sensor_link.py', ['status'], f.port)
            check('bench: status of a blank board', c, t, s, 0, ['NOT SEEN'], [' seen '])
            c, t, s = tool('sensor_link.py', ['cal', 'gyro'] + o, f.port)
            check('bench: set zero fails without a gyro', c, t, s, 1, ['failed:'], ['done:'])
        with Fake('mute') as f:
            c, t, s = tool('sensor_link.py', ['status'], f.port)
            check('bench: board that never answers', c, t, s, 1)
    finally:
        shutil.rmtree(out, ignore_errors=True)


def main():
    print('platform %s, python %s' % (sys.platform, sys.version.split()[0]), flush=True)

    with Fake('healthy') as f:
        c, o, s = tool('sensor_test.py', [], f.port)
        check('healthy board: plain test', c, o, s, 0, ['RESULT: 5 of 5 pass', 'raw PX4 output saved'], [' FAIL ', ' WARN '])
        if verdicts(o) != 'IMU1=PASS IMU2=PASS BARO1=PASS BARO2=PASS MAG=PASS':
            results.append(False); print('BAD  verdicts: ' + verdicts(o))
        if not VERBOSE:
            print('\n'.join('     | ' + line for line in o.rstrip().split('\n')), flush=True)     # the PASS report, to read
        c, o, s = tool('sensor_test.py', ['--watch', '3'], f.port)
        check('healthy board: --watch', c, o, s, 0, ['WATCH RESULT: no drop-outs on IMU1, IMU2, BARO1, BARO2, MAG'], ['DROP-OUTS'])
        c, o, s = tool('mavsh.py', ['ver all', 'nosuchcommand'], f.port)
        check('mavsh.py: commands and their answers', c, o, s, 0, ['HW arch: KMUTNB_AO_HORIZON', 'nosuchcommand: command not found'])

    with Fake('blank') as f:
        c, o, s = tool('sensor_test.py', [], f.port)
        check('blank board: plain test', c, o, s, 1, ['RESULT: 0 of 5 pass, 5 FAIL', 'PX4 does not see the chip', '--diagnose'])
        c, o, s = tool('sensor_test.py', ['--watch', '2'], f.port)
        check('blank board: --watch', c, o, s, 1, ['nothing to watch'])
        c, o, s = tool('sensor_test.py', ['--diagnose'], f.port, timeout=900)
        check('blank board: --diagnose and reboot', c, o, s, 1,
              ['I2C2 lines idle: SCL=1 SDA=1', '0x63 U501 ICP-20100 BARO1  silent', '0x46 U502 BMP581    BARO2  silent',
               '0x0C U503 IST8310   MAG    silent', 'silent, as it must be', 'IMU1 U401 SPI WHO_AM_I = 0x00',
               'IMU2 U402 SPI WHO_AM_I = 0x00', 'does not answer on I2C either', '(board rebooted; wait 15 s'])
        c, o, s = tool('sensor_test.py', [], f.port)
        check('blank board: test again after the reboot', c, o, s, 1, ['RESULT: 0 of 5 pass, 5 FAIL'])

    with Fake('baro1_errors') as f:
        c, o, s = tool('sensor_test.py', [], f.port)
        check('BARO1 errors rising: plain test', c, o, s, 1, ['RESULT: 4 of 5 pass, 1 FAIL', 'error counter rising'])
        if verdicts(o) != 'IMU1=PASS IMU2=PASS BARO1=FAIL BARO2=PASS MAG=PASS':
            results.append(False); print('BAD  verdicts: ' + verdicts(o))
        c, o, s = tool('sensor_test.py', ['--watch', '3'], f.port)
        check('BARO1 errors rising: --watch', c, o, s, 1, ['DROP-OUTS: BARO1'])

    with Fake('imu2_missing') as f:
        c, o, s = tool('sensor_test.py', [], f.port)
        check('IMU2 missing: plain test', c, o, s, 1, ['RESULT: 4 of 5 pass, 1 FAIL'])
        if verdicts(o) != 'IMU1=PASS IMU2=FAIL BARO1=PASS BARO2=PASS MAG=PASS':
            results.append(False); print('BAD  verdicts: ' + verdicts(o))
        c, o, s = tool('sensor_test.py', ['--diagnose'], f.port, timeout=900)
        check('IMU2 missing: --diagnose probes only IMU2', c, o, s, 1,
              ['IMU2 U402 SPI WHO_AM_I', '(board rebooted; wait 15 s'], ['IMU1 U401 SPI WHO_AM_I', 'I2C2 lines idle'])

    with Fake('mute') as f:
        c, o, s = tool('sensor_test.py', [], f.port)
        check('board that never answers', c, o, s, 1, ['does not answer (no MAVLink heartbeat in 15 s)'])

    bench_cases()

    c, o, s = tool('sensor_test.py', [], 'tcp:127.0.0.1:9')            # nothing listens there
    check('port that cannot be opened', c, o, s, 1, ['Cannot open tcp:127.0.0.1:9'])
    sys.path.insert(0, HERE)
    import mavsh
    os.environ.pop('PORT', None)
    if mavsh.find_port():
        print('skip "no board on USB": a real board is connected to this machine (%s)' % mavsh.find_port())
    else:
        c, o, s = tool('sensor_test.py', [])
        check('no board on USB', c, o, s, 1, ['Board not found on USB'])

    # port detection by USB id, with what pyserial reports on Windows, Linux and macOS
    code = ('import sys; sys.path.insert(0, %r); import mavsh\n'
            'from serial.tools import list_ports\n'
            'class P:\n'
            '    def __init__(s, d, v, p): s.device, s.vid, s.pid = d, v, p\n'
            'for dev in ("COM7", "/dev/ttyACM1", "/dev/cu.usbmodem01"):\n'
            '    list_ports.comports = lambda dev=dev: [P("COM1", None, None), P("X", 0x26AC, 0x0038), P(dev, 0x3185, 0x0038)]\n'
            '    assert mavsh.find_port() == dev, mavsh.find_port()\n'
            'list_ports.comports = lambda: [P("COM1", None, None), P("COM3", 0x3185, 0x1016)]\n'
            'mavsh.glob.glob = lambda *a: []\n'
            'assert mavsh.find_port() is None, mavsh.find_port()\n'
            'print("ports ok")\n') % HERE
    env = dict(ENV); env.pop('PORT', None)
    t0 = time.time()
    r = subprocess.run([PY, '-c', code], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    check('port detection by USB id (COMx, ttyACM, cu.usbmodem)', r.returncode, r.stdout, time.time() - t0, 0, ['ports ok'])

    if os.name == 'posix':                                               # a serial device through pyserial
        with Fake('healthy', pty=True) as f:
            c, o, s = tool('sensor_test.py', [], f.port)
            check('serial port (pty): healthy, plain test', c, o, s, 0, ['RESULT: 5 of 5 pass'])
        with Fake('blank', pty=True) as f:
            c, o, s = tool('sensor_test.py', ['--diagnose'], f.port, timeout=900)
            check('serial port (pty): blank, --diagnose', c, o, s, 1, ['RESULT: 0 of 5 pass, 5 FAIL', 'does not answer on I2C either',
                                                                      '(board rebooted; wait 15 s'])
    else:
        print('skip the pseudo serial port cases: not available on this system')

    print('E2E %s: %d of %d checks ok' % ('PASS' if all(results) else 'FAIL', sum(results), len(results)))
    raise SystemExit(0 if all(results) else 1)


if __name__ == '__main__':
    main()
