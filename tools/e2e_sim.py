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
