#!/usr/bin/env python3
"""A stand-in for an AO-Horizon running PX4, so that the PC-side tools can be tested end to end on
machines that have no board (the self-test workflow on Windows and macOS).

It speaks real MAVLink: heartbeats, and the NSH shell through SERIAL_CONTROL (device 10) with the
framing recorded from Rev A ("<command>\\n<output>nsh> ESC[K"). The tools therefore run their real
transport code against it; only the USB serial driver of the operating system is not exercised.

  fake_board.py --tcp --scenario healthy    listen on 127.0.0.1, free port   -> PORT=tcp:127.0.0.1:<n>
  fake_board.py --pty --scenario blank      Linux/macOS: a pseudo serial port -> PORT=/dev/pts/<n>

It prints "READY <port>" once it accepts connections. Scenarios:

  healthy        all five sensors publish sensible data
  blank          no sensor is seen (Rev A before the rework)
  baro1_errors   all seen, the error counter of BARO1 keeps rising
  imu2_missing   IMU2 is not seen, the other four are fine
  mute           accepts the connection but never sends anything (board hung or in the bootloader)
  external       healthy, with a GPS + compass on GPS1 and a power module; an airspeed sensor and a lidar are wired
                 but PX4 starts their drivers only after SENS_EN_MS4525DO = 1 / SENS_TFMINI_CFG = 103 and a reboot
  external_all   the same, with both drivers already enabled

Answers: listener, uorb top, <driver> status/stop, commander check, dmesg, echo, sleep, ver all,
reboot, and gpio read/write with every pin floating (no chip answers a bit-banged probe).

For the sensor bench (tools/sensor_link.py, tools/sensor_bench.py) it also behaves like a board lying
almost flat on a table (class Bench): it streams ATTITUDE, HIGHRES_IMU and SCALED_PRESSURE/2 while a
ground station sends heartbeats, answers PARAM_REQUEST_READ and SET_MESSAGE_INTERVAL, publishes
vehicle_imu_status / sensor_combined / vehicle_magnetometer, and runs the four calibrations of
MAV_CMD_PREFLIGHT_CALIBRATION with the "[cal]" status texts of PX4 v1.16.2 (the six sides complete by
themselves, a second or so each) and then stores CAL_* / SENS_BOARD_*_OFF the way the real ones do.
Asking for HIGHRES_IMU at 100 Hz or more makes it turn 90 degrees about +Z (2 s at rest, then 30 deg/s for 3 s).
"""
import math, os, random, select, socket, struct, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sensor_test  # noqa: E402  (its simulated PX4 answers are reused here)
from pymavlink import mavutil  # noqa: E402

ML = mavutil.mavlink
ALL = [p['key'] for p in sensor_test.PARTS]
SCENARIOS = {
    'healthy': {},
    'blank': dict(absent=ALL),
    'baro1_errors': dict(errors={'BARO1': 2}),
    'imu2_missing': dict(absent=('IMU2',)),
    'mute': {},
    'external': {},          # healthy, plus GPS with its compass and a power module; airspeed and lidar wired, drivers off
    'external_all': {},      # the same with the airspeed and lidar drivers already enabled
}
BANNER = '\nNuttShell (NSH) NuttX-12.12.0\nnsh> \x1b[K'
PROMPT = 'nsh> \x1b[K'


class TcpLink:
    def __init__(self):
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.bind(('127.0.0.1', 0))
        self.srv.listen(1)
        self.srv.settimeout(0.02)
        self.name = 'tcp:127.0.0.1:%d' % self.srv.getsockname()[1]
        self.c = None

    def read(self):
        if self.c is None:
            try:
                self.c, _ = self.srv.accept()
            except socket.timeout:
                return b''
            self.c.settimeout(0.02)
            self.c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.fresh = True
        try:
            data = self.c.recv(4096)
        except socket.timeout:
            return b''
        except OSError:
            data = b''
        if not data:
            self.drop()                       # the client went away
        return data

    def write(self, data):
        if self.c is not None:
            try:
                self.c.sendall(data)
            except OSError:
                self.drop()

    def drop(self):
        if self.c is not None:
            try:
                self.c.close()
            except OSError:
                pass
        self.c = None


class PtyLink:
    def __init__(self):
        import pty, tty
        self.m, self.s = pty.openpty()        # the slave stays open here so the port outlives a client
        tty.setraw(self.s)
        os.set_blocking(self.m, False)
        self.name = os.ttyname(self.s)

    def read(self):
        if select.select([self.m], [], [], 0.02)[0]:
            try:
                return os.read(self.m, 4096)
            except OSError:
                return b''
        return b''

    def write(self, data):
        try:
            os.write(self.m, data)
        except OSError:
            pass                               # nobody reads yet and the buffer is full

    def drop(self):
        pass


G = 9.80665
SIDES = ('down', 'up', 'front', 'back', 'left', 'right')
STREAM_ID = {30: 'ATTITUDE', 105: 'HIGHRES_IMU', 29: 'SCALED_PRESSURE', 137: 'SCALED_PRESSURE2'}
# what the raw chips read, sensor frame (rad/s, m/s2, deg C); device ids as PX4 prints them
IMU = {'IMU1': dict(gid=2621450, aid=2621458, dev='SPI:1 (0x00)', g=(0.0052, -0.0035, 0.0021), a=(0.05, -0.03, -9.79), temp=36.5),
       'IMU2': dict(gid=2621482, aid=2621490, dev='SPI:4 (0x00)', g=(-0.0040, 0.0061, -0.0018), a=(-0.11, 0.07, -9.84), temp=37.1)}
MAG_ID, MAG_RAW, MAG_IRON = 5046282, (0.21, 0.02, -0.36), (0.03, -0.02, 0.01)
BARO_HPA = {'BARO1': (1008.50, 35.2), 'BARO2': (1008.62, 34.6)}
# external sensors (scenarios "external*"): what they measure
GPS_AT, GPS_SIGMA_M = (13.75, 100.50, 12.5), 0.25               # lat, lon (deg), altitude MSL (m); position noise
EXT_MAG_ID, EXT_MAG_RAW, EXT_MAG_IRON = 396569, (0.19, -0.05, 0.38), (0.01, 0.02, -0.01)
DPRES_PA, LIDAR_M, BATTERY = 12.3, 1.234, (16.05, 0.42)         # pitot at rest (its offset), wall distance, volts and amps


def _dcm(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return [[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy], [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
            [-sp, sr * cp, cr * cp]]


def _mul(M, v):
    return [sum(M[i][j] * v[j] for j in range(3)) for i in range(3)]


def _topic(name, blocks):
    if not blocks:
        return 'never published\n'
    if len(blocks) == 1:
        return '\nTOPIC: %s\n' % name + sensor_test._block(name, blocks[0])
    return '\nTOPIC: %s %d instances\n' % (name, len(blocks)) + ''.join(
        '\nInstance %d:\n' % i + sensor_test._block(name, b) for i, b in enumerate(blocks))


def _vec(v):
    return '[%s]' % ', '.join('%.5f' % x for x in v)


class Bench:
    """The measured world of the simulated board and its calibration state."""

    def __init__(self, scenario):
        scn = SCENARIOS[scenario]
        self.absent = set(scn.get('absent', ()))
        self.mag_raw = scn.get('mag', MAG_RAW)
        self.rng, self.t0 = random.Random(1), time.time()
        self.p = {'SENS_BOARD_ROT': 0, 'SENS_BOARD_X_OFF': 0.0, 'SENS_BOARD_Y_OFF': 0.0, 'SENS_BOARD_Z_OFF': 0.0}
        for i in range(4):
            for kind, scale in (('GYRO', False), ('ACC', True), ('MAG', True)):
                self.p['CAL_%s%d_ID' % (kind, i)] = 0
                for a in 'XYZ':
                    self.p['CAL_%s%d_%sOFF' % (kind, i, a)] = 0.0
                    if scale:
                        self.p['CAL_%s%d_%sSCALE' % (kind, i, a)] = 1.0
                    if kind == 'MAG':
                        self.p['CAL_MAG%d_%sODIAG' % (i, a)] = 0.0
        self.wired = scenario.startswith('external')
        on = scenario == 'external_all'
        self.p.update({'SENS_DPRES_OFF': 0.0, 'SENS_EN_MS4525DO': int(on), 'SENS_TFMINI_CFG': 103 if on else 0,
                       'SENS_EN_INA226': int(on), 'SENS_EN_INA228': int(not on)})      # the board default: the INA228 driver
        self.boot()
        self.rate = {'ATTITUDE': 50.0, 'HIGHRES_IMU': 50.0, 'SCALED_PRESSURE': 1.0, 'SCALED_PRESSURE2': 1.0, 'GPS_RAW_INT': 5.0}
        self.due = {k: 0.0 for k in self.rate}
        self.cal, self.gcs, self.turn0, self.yaw0, self.turned = None, 0.0, None, 75.0, 0.0

    def boot(self):
        """Which optional drivers PX4 starts: decided once at boot from the parameters, as rc.sensors / rc.serial do."""
        self.aspd = self.wired and self.p['SENS_EN_MS4525DO'] == 1
        self.lidar = self.wired and self.p['SENS_TFMINI_CFG'] == 103
        self.pm = self.wired and self.p['SENS_EN_INA226'] == 1      # the module is the INA226 kind (0x41), as on Rev A's bench

    def imus(self):
        return [k for k in ('IMU1', 'IMU2') if k not in self.absent]

    def noise(self, s):
        return self.rng.gauss(0.0, s)

    # ---- the readings
    def level_R(self):
        return _dcm(math.radians(self.p['SENS_BOARD_X_OFF']), math.radians(self.p['SENS_BOARD_Y_OFF']), 0.0)

    def turn(self, t):
        """(degrees turned about +Z so far, rate in rad/s now)"""
        if self.turn0 is None or t < self.turn0:
            return 0.0, 0.0
        dt = t - self.turn0
        return (30.0 * dt, math.radians(30.0)) if dt < 3.0 else (90.0, 0.0)

    def gyro_raw(self, key, t, sigma=0.0006):
        return [IMU[key]['g'][i] + self.noise(sigma) + (self.turn(t)[1] if i == 2 else 0.0) for i in range(3)]

    def accel_raw(self, key, sigma=0.004):
        return [IMU[key]['a'][i] + self.noise(sigma) for i in range(3)]

    def slot(self, kind, dev):
        for i in range(4):
            if self.p['CAL_%s%d_ID' % (kind, i)] == dev:
                return i
        return None

    def corrected(self, kind, dev, raw):
        """PX4: rotation * ((raw - offset) .* scale)"""
        i = self.slot(kind, dev)
        if i is not None:
            raw = [(raw[j] - self.p['CAL_%s%d_%sOFF' % (kind, i, a)]) * self.p.get('CAL_%s%d_%sSCALE' % (kind, i, a), 1.0)
                   for j, a in enumerate('XYZ')]
        return _mul(self.level_R(), raw)

    def attitude(self, t):
        """Roll and pitch = what the corrected accelerometer of the first IMU says; yaw = 75 deg plus the turn."""
        ks = self.imus()
        a = self.corrected('ACC', IMU[ks[0]]['aid'], list(IMU[ks[0]]['a'])) if ks else [0.0, 0.0, -G]
        if 'MAG' not in self.absent:                    # the yaw follows the corrected compass
            m = self.corrected('MAG', MAG_ID, list(self.mag_raw))
            self.yaw0 = math.degrees(math.atan2(-m[1], m[0])) + self.turned
        return (math.atan2(-a[1], -a[2]) + self.noise(2e-4), math.atan2(a[0], math.hypot(a[1], a[2])) + self.noise(2e-4),
                math.radians(self.yaw0 + self.turn(t)[0]) + self.noise(3e-4))

    def mag(self):
        raw = [self.mag_raw[i] + self.noise(0.0015) for i in range(3)]
        return raw, self.corrected('MAG', MAG_ID, raw)

    # ---- uORB topics through `listener`
    def listener(self, topic, t):
        ts = lambda: [('timestamp', '%d (0.004000 seconds ago)' % ((t - self.t0) * 1e6)),
                      ('timestamp_sample', '%d (120 us before timestamp)' % ((t - self.t0) * 1e6 - 120))]
        if topic == 'vehicle_imu_status':
            R, blocks = self.level_R(), []
            for k in self.imus():
                d = IMU[k]
                blocks.append([('timestamp', ts()[0][1]), ('accel_device_id', '%d (Type: 0x28, %s)' % (d['aid'], d['dev'])),
                               ('gyro_device_id', '%d (Type: 0x28, %s)' % (d['gid'], d['dev'])),
                               ('accel_clipping', '[0, 0, 0]'), ('gyro_clipping', '[0, 0, 0]'), ('accel_error_count', '0'), ('gyro_error_count', '0'),
                               ('accel_rate_hz', '800.00000'), ('gyro_rate_hz', '800.00000'), ('accel_raw_rate_hz', '6400.00000'),
                               ('gyro_raw_rate_hz', '6400.00000'), ('accel_vibration_metric', '0.01200'), ('gyro_vibration_metric', '0.00080'),
                               ('delta_angle_coning_metric', '0.00000'),
                               ('mean_accel', _vec(_mul(R, self.accel_raw(k, 0.0006)))), ('mean_gyro', _vec(_mul(R, self.gyro_raw(k, t, 0.00003)))),
                               ('var_accel', '[0.00020, 0.00019, 0.00024]'), ('var_gyro', '[0.00000, 0.00000, 0.00000]'),
                               ('temperature_accel', '%.5f' % d['temp']), ('temperature_gyro', '%.5f' % d['temp'])])
            return _topic(topic, blocks)
        if topic == 'sensor_combined':
            ks = self.imus()
            if not ks:
                return 'never published\n'
            d = IMU[ks[0]]
            return _topic(topic, [[('timestamp', ts()[0][1]), ('gyro_rad', _vec(self.corrected('GYRO', d['gid'], self.gyro_raw(ks[0], t)))),
                                   ('gyro_integral_dt', '5000'), ('accelerometer_timestamp_relative', '0'),
                                   ('accelerometer_m_s2', _vec(self.corrected('ACC', d['aid'], self.accel_raw(ks[0])))),
                                   ('accelerometer_integral_dt', '5000'), ('accelerometer_clipping', '0'), ('gyro_clipping', '0'),
                                   ('accel_calibration_count', '0'), ('gyro_calibration_count', '0')]])
        if topic == 'vehicle_magnetometer':
            if self.wired:                              # PX4 publishes the selected compass: the external one
                raw = [EXT_MAG_RAW[i] + self.noise(0.0015) for i in range(3)]
                return _topic(topic, [ts() + [('device_id', '%d (Type: 0x06, I2C:1 (0x0E))' % EXT_MAG_ID),
                                             ('magnetometer_ga', _vec(self.corrected('MAG', EXT_MAG_ID, raw))), ('calibration_count', '0')]])
            if 'MAG' in self.absent:
                return 'never published\n'
            return _topic(topic, [ts() + [('device_id', '%d (Type: 0x06, I2C:2 (0x0C))' % MAG_ID), ('magnetometer_ga', _vec(self.mag()[1])),
                                         ('calibration_count', '0')]])
        if topic == 'sensor_mag' and self.wired:
            blocks = []
            for dev, base in (('%d (Type: 0x06, I2C:2 (0x0C))' % MAG_ID, self.mag_raw), ('%d (Type: 0x06, I2C:1 (0x0E))' % EXT_MAG_ID, EXT_MAG_RAW)):
                v = [base[i] + self.noise(0.0015) for i in range(3)]
                blocks.append(ts() + [('device_id', dev), ('x', '%.5f' % v[0]), ('y', '%.5f' % v[1]), ('z', '%.5f' % v[2]),
                                      ('temperature', 'nan'), ('error_count', '0')])
            return _topic(topic, blocks)
        if topic == 'sensor_gps':
            if not self.wired:
                return 'never published\n'
            lat, lon, alt = self.gps()
            return _topic(topic, [ts() + [('latitude_deg', '%.6f' % lat), ('longitude_deg', '%.6f' % lon), ('altitude_msl_m', '%.6f' % alt),
                                         ('device_id', '11468804 (Type: 0xAF, SERIAL:1 (0x00))'), ('eph', '0.90000'), ('epv', '1.60000'),
                                         ('hdop', '0.80000'), ('vdop', '1.20000'), ('noise_per_ms', '92'), ('jamming_indicator', '8'),
                                         ('vel_m_s', '0.03000'), ('fix_type', '3'), ('satellites_used', '14')]])
        if topic in ('differential_pressure', 'airspeed'):
            if not self.aspd:
                return 'never published\n'
            dp = DPRES_PA + self.noise(0.6)
            if topic == 'differential_pressure':
                return _topic(topic, [ts() + [('device_id', '4744232 (Type: 0x48, I2C:4 (0x28))'), ('differential_pressure_pa', '%.5f' % dp),
                                             ('temperature', '31.20000'), ('error_count', '0')]])
            ias = math.sqrt(2.0 * max(dp - self.p['SENS_DPRES_OFF'], 0.0) / 1.225)
            return _topic(topic, [ts() + [('indicated_airspeed_m_s', '%.5f' % ias), ('true_airspeed_m_s', '%.5f' % (ias * 1.02)), ('confidence', '1.00000')]])
        if topic == 'distance_sensor':
            if not self.lidar:
                return 'never published\n'
            return _topic(topic, [[('timestamp', ts()[0][1]), ('device_id', '7405573 (Type: 0x71, SERIAL:5 (0x00))'), ('min_distance', '0.20000'),
                                   ('max_distance', '8.00000'), ('current_distance', '%.5f' % (LIDAR_M + self.noise(0.004))), ('variance', '0.00000'),
                                   ('signal_quality', '96'), ('type', '0'), ('orientation', '25')]])
        if topic == 'battery_status':
            if not self.pm:
                return 'never published\n'
            return _topic(topic, [[('timestamp', ts()[0][1]), ('voltage_v', '%.5f' % (BATTERY[0] + self.noise(0.008))),
                                   ('current_a', '%.5f' % (BATTERY[1] + self.noise(0.01))), ('connected', 'True'), ('cell_count', '4')]])
        return None

    def gps(self):
        """(lat, lon, alt) of one fix: the antenna does not move, the solution wanders by GPS_SIGMA_M."""
        north, east = self.noise(GPS_SIGMA_M), self.noise(GPS_SIGMA_M)
        return (GPS_AT[0] + north / 110606.0, GPS_AT[1] + east / (111320.0 * math.cos(math.radians(GPS_AT[0]))), GPS_AT[2] + self.noise(0.5))

    def i2cdetect(self, bus):
        found = {1: (0x0E, 0x39), 4: (0x28, 0x41)}.get(bus, ()) if self.wired else ()
        rows = ['%02x: %s ' % (r, ' '.join('%02x' % (r + c) if r + c in found else '--' for c in range(16))) for r in range(0, 0x80, 0x10)]
        return 'Scanning I2C bus: %d\n     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f\n%s\n' % (bus, '\n'.join(rows))

    def gps_status(self):
        return ('INFO  [gps] Main GPS\nINFO  [gps] protocol: UBX\nINFO  [gps] status: %s, port: /dev/ttyS1, baudrate: %d\n'
                'INFO  [gps] sat info: disabled\nINFO  [gps] rate reading: \t\t  %4d B/s\n' % (('OK', 115200, 1240) if self.wired else ('NOT OK', 0, 0)))

    def param_show(self, pattern):
        names = sorted(n for n in self.p if n.startswith(pattern.rstrip('*')) or n == pattern)
        lines = ['x + %s [%d,%d] : %s' % (n, i, i, ('%d' if isinstance(self.p[n], int) else '%.4f') % self.p[n]) for i, n in enumerate(names)]
        return 'Symbols: x = used, + = saved, * = unsaved\n' + '\n'.join(lines) + '\n\n %d/%d parameters used.\n' % (len(names), len(self.p))

    # ---- MAVLink
    def message(self, m, board, now):
        ty = m.get_type()
        if ty == 'HEARTBEAT':
            self.gcs = now
        elif ty == 'PARAM_REQUEST_READ':
            name = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
            if name in self.p:
                v = self.p[name]
                if isinstance(v, int):
                    board.mav.param_value_send(name.encode(), struct.unpack('<f', struct.pack('<i', v))[0], ML.MAV_PARAM_TYPE_INT32, len(self.p), 0)
                else:
                    board.mav.param_value_send(name.encode(), float(v), ML.MAV_PARAM_TYPE_REAL32, len(self.p), 0)
        elif ty == 'PARAM_SET':
            name = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
            if name in self.p:
                if isinstance(self.p[name], int):
                    self.p[name] = struct.unpack('<i', struct.pack('<f', m.param_value))[0]
                    board.mav.param_value_send(name.encode(), m.param_value, ML.MAV_PARAM_TYPE_INT32, len(self.p), 0)
                else:
                    self.p[name] = float(m.param_value)
                    board.mav.param_value_send(name.encode(), float(m.param_value), ML.MAV_PARAM_TYPE_REAL32, len(self.p), 0)
        elif ty == 'COMMAND_LONG' and m.command == ML.MAV_CMD_SET_MESSAGE_INTERVAL:
            name = STREAM_ID.get(int(m.param1 + 0.5))
            if name and m.param2 > 0:
                self.rate[name] = 1e6 / m.param2
                if name == 'HIGHRES_IMU' and self.rate[name] >= 100.0:          # a rotation test begins: turn the board
                    self.turned += self.turn(now)[0]
                    self.yaw0 += self.turn(now)[0]
                    self.turn0 = now + 2.0                                       # after the at-rest part of the test
            board.mav.command_ack_send(m.command, ML.MAV_RESULT_ACCEPTED if name else ML.MAV_RESULT_FAILED)
        elif ty == 'COMMAND_LONG' and m.command == ML.MAV_CMD_PREFLIGHT_CALIBRATION:
            p = [int(x) for x in (m.param1, m.param2, m.param3, m.param4, m.param5, m.param6, m.param7)]
            kind = ('gyro' if p[0] == 1 else 'mag' if p[1] == 1 else 'accel' if p[4] == 1 else 'level' if p[4] == 2 else
                    'airspeed' if p[5] in (1, 2) else None)
            if self.cal is not None:
                board.mav.command_ack_send(m.command, ML.MAV_RESULT_TEMPORARILY_REJECTED)    # the worker is busy
                if not any(p[:6]):
                    self.cal = dict(kind=self.cal['kind'], seq=[(now, '[cal] calibration cancelled')], ok=False)
            elif kind is None:
                board.mav.command_ack_send(m.command, ML.MAV_RESULT_ACCEPTED if not any(p) else ML.MAV_RESULT_UNSUPPORTED)
            else:
                board.mav.command_ack_send(m.command, ML.MAV_RESULT_ACCEPTED)
                self.start_cal(kind, now)

    def start_cal(self, kind, now):
        seq, t = [], now

        def say(dt, text):
            nonlocal t
            t += dt
            seq.append((t, text))
        say(0.05, '[cal] calibration started: 2 %s' % kind)
        missing = {'mag': 'No mags found', 'gyro': 'No gyros found', 'accel': '[cal] calibration failed: reading sensor',
                   'level': 'attitude estimator not running - check system boot', 'airspeed': '[cal] calibration failed: reading sensor'}[kind]
        ok = ('MAG' not in self.absent) if kind == 'mag' else self.aspd if kind == 'airspeed' else bool(self.imus())
        if kind == 'airspeed' and ok:                   # airspeed_calibration.cpp: the offset at rest, then a blow to check the sign
            say(0.05, '[cal] Ensure sensor is not measuring wind')
            for pr in (0, 20, 40, 60, 80):
                say(0.3, '[cal] progress <%d>' % pr)
            say(0.05, '[cal] Offset of %d Pascal' % DPRES_PA)
            say(0.05, '[cal] Blow into front of pitot without touching')
            say(0.8, '[cal] Create air pressure! (got 3, wanted: 50 Pa)')
            say(0.8, '[cal] Positive pressure: OK (63 Pa)')
            say(0.05, '[cal] progress <100>')
            say(0.05, '[cal] calibration done: airspeed')
        elif not ok:
            say(0.2, missing)
            say(0.05, '[cal] calibration failed: %s' % kind)
        elif kind in ('gyro', 'level'):
            for pr in (0, 20, 40, 60, 80, 100):
                say(0.3 if kind == 'gyro' else 0.15, '[cal] progress <%d>' % pr)
            say(0.05, '[cal] calibration done: %s' % kind)
        else:
            for n, side in enumerate(SIDES):
                say(0.1, '[cal] pending:' + ''.join(' ' + s for s in SIDES[n:]))
                say(0.02, '[cal] hold vehicle still on a pending side')
                say(0.3, '[cal] %s orientation detected' % side)
                if kind == 'mag':
                    say(0.02, '[cal] Rotate vehicle')
                    say(0.3, '[cal] progress <%d>' % (100 * n // 6 + 8))
                else:
                    say(0.02, '[cal] Hold still, measuring %s side' % side)
                    say(0.3, '[cal] %s side result: [%.3f %.3f %.3f]' % ((side,) + tuple(IMU[self.imus()[0]]['a'])))
                    say(0.02, '[cal] progress <%d>' % (17 * (n + 1)))
                say(0.05, '[cal] %s side done, rotate to a different side' % side)
            say(0.02, '[cal] progress <100>')
            say(0.05, '[cal] calibration done: %s' % kind)
        self.cal = dict(kind=kind, seq=seq, ok=ok)

    def store(self, kind):
        if kind in ('gyro', 'accel'):
            for i, k in enumerate(self.imus()):
                d = IMU[k]
                if kind == 'gyro':
                    self.p['CAL_GYRO%d_ID' % i] = d['gid']
                    for j, a in enumerate('XYZ'):
                        self.p['CAL_GYRO%d_%sOFF' % (i, a)] = d['g'][j]
                else:
                    self.p['CAL_ACC%d_ID' % i] = d['aid']
                    # the board really is a little off level: (0.03, -0.02) m/s2 is tilt, the rest is sensor offset
                    self.p.update({'CAL_ACC%d_XOFF' % i: d['a'][0] - 0.03, 'CAL_ACC%d_YOFF' % i: d['a'][1] + 0.02, 'CAL_ACC%d_ZOFF' % i: 0.0,
                                   'CAL_ACC%d_ZSCALE' % i: G / abs(d['a'][2])})
        elif kind == 'airspeed':
            self.p['SENS_DPRES_OFF'] = DPRES_PA
        elif kind == 'mag':
            if self.wired:
                self.p.update({'CAL_MAG1_ID': EXT_MAG_ID, 'CAL_MAG1_XSCALE': 1.02})
                for j, a in enumerate('XYZ'):
                    self.p['CAL_MAG1_%sOFF' % a] = EXT_MAG_IRON[j]
            self.p['CAL_MAG0_ID'] = MAG_ID
            for j, a in enumerate('XYZ'):
                self.p['CAL_MAG0_%sOFF' % a] = MAG_IRON[j]
            self.p.update({'CAL_MAG0_XSCALE': 1.01, 'CAL_MAG0_YSCALE': 0.99})      # the six-side fit also finds a scale
        else:                                           # level: the attitude without the old adjustment becomes the adjustment
            self.p['SENS_BOARD_X_OFF'] = self.p['SENS_BOARD_Y_OFF'] = 0.0
            roll, pitch, _ = self.attitude(time.time())
            self.p['SENS_BOARD_X_OFF'], self.p['SENS_BOARD_Y_OFF'] = math.degrees(roll), math.degrees(pitch)

    def step(self, board, now):
        if self.cal is not None:
            while self.cal['seq'] and self.cal['seq'][0][0] <= now:
                text = self.cal['seq'].pop(0)[1]
                if text.startswith('[cal] calibration done'):
                    self.store(self.cal['kind'])
                board.mav.statustext_send(ML.MAV_SEVERITY_INFO, text.encode()[:50])
            if not self.cal['seq']:
                self.cal = None
        if now - self.gcs > 3.0:                        # nobody listens: do not fill the port
            return
        boot = lambda t: int((t - self.t0) * 1000)
        baros = [k for k in ('BARO1', 'BARO2') if k not in self.absent]
        for name, hz in self.rate.items():
            if now - self.due[name] > 0.3:
                self.due[name] = now
            while self.due[name] <= now:
                t = self.due[name]
                self.due[name] += 1.0 / hz
                if name == 'ATTITUDE' and self.imus():
                    roll, pitch, yaw = self.attitude(t)
                    board.mav.attitude_send(boot(t), roll, pitch, math.atan2(math.sin(yaw), math.cos(yaw)), 0.0, 0.0, self.turn(t)[1])
                elif name == 'HIGHRES_IMU' and self.imus():
                    d = IMU[self.imus()[0]]
                    a, g = self.corrected('ACC', d['aid'], self.accel_raw(self.imus()[0])), self.corrected('GYRO', d['gid'], self.gyro_raw(self.imus()[0], t))
                    mg = self.mag()[1]
                    board.mav.highres_imu_send(int((t - self.t0) * 1e6), a[0], a[1], a[2], g[0], g[1], g[2], mg[0], mg[1], mg[2],
                                               BARO_HPA['BARO1'][0], 0.0, 40.0, 30.0, 0xFFFF)
                elif name == 'GPS_RAW_INT':
                    if self.wired:
                        lat, lon, alt = self.gps()
                        board.mav.gps_raw_int_send(int((t - self.t0) * 1e6), 3, int(round(lat * 1e7)), int(round(lon * 1e7)), int(round(alt * 1e3)),
                                                   80, 120, 3, 0, 14)
                elif name.startswith('SCALED_PRESSURE'):
                    i = 0 if name == 'SCALED_PRESSURE' else 1
                    if i < len(baros):
                        hpa, temp = BARO_HPA[baros[i]]
                        send = board.mav.scaled_pressure_send if i == 0 else board.mav.scaled_pressure2_send
                        send(boot(t), hpa + self.noise(0.015), 0.0, int(temp * 100))


class Board:
    def __init__(self, link, scenario):
        self.link, self.scenario = link, scenario
        self.px4 = sensor_test._fake(SCENARIOS[scenario])
        self.bench = Bench(scenario)
        self.out = bytearray()
        self.mav = ML.MAVLink(self, srcSystem=1, srcComponent=1)
        self.mav.robust_parsing = True
        self.inbuf, self.greeted, self.quiet_until, self.last_hb = '', False, 0.0, 0.0

    def write(self, data):                     # MAVLink packs into this
        self.out += data

    def say(self, text):
        while text:
            chunk, text = text[:70], text[70:]
            self.mav.serial_control_send(10, ML.SERIAL_CONTROL_FLAG_REPLY, 0, 0, len(chunk),
                                         [ord(c) for c in chunk] + [0] * (70 - len(chunk)))

    def gpio(self, words):
        if len(words) >= 4 and words[1] == 'write':
            return 'OK\n'
        if len(words) >= 3 and words[1] == 'read':
            pull = words[3] if len(words) > 3 and words[3] in ('PULLUP', 'PULLDOWN') else None
            level = 1 if pull == 'PULLUP' else 0 if pull == 'PULLDOWN' else int(words[2] in ('B10', 'B11'))
            return '%d OK\n' % level           # B10/B11 = I2C2, held high by the 2k pull-ups
        return 'FAIL\n'

    def answer(self, cmd):
        words = cmd.split()
        if words[0] == 'echo':
            return ' '.join(words[1:]) + '\n'
        if words[0] == 'sleep':
            time.sleep(float(words[1]))
            return ''
        if words[0] == 'gpio':
            return self.gpio(words)
        if cmd == 'ver all':
            return 'HW arch: KMUTNB_AO_HORIZON\nPX4 version: simulated by tools/fake_board.py\n'
        if words[-1] == 'stop':
            return ''
        if words[0] == 'listener' and len(words) == 2:
            text = self.bench.listener(words[1], time.time())
            if text is not None:
                return text
            if words[1] not in sensor_test.TOPICS:
                return 'never published\n'
        if cmd == 'param save':
            return ''
        if words[0] == 'i2cdetect' and len(words) == 3:
            return self.bench.i2cdetect(int(words[2]))
        if cmd == 'gps status':
            return self.bench.gps_status()
        if words[0] == 'param' and len(words) >= 3 and words[1] == 'show':
            return self.bench.param_show(words[-1])
        if words[0] in ('listener', 'uorb', 'commander', 'dmesg') or words[-1] == 'status':
            text = self.px4([cmd])[0][1]
            return text[len(cmd) + 1:text.rindex('nsh>')]
        return 'nsh: %s: command not found\n' % words[0]

    def line(self, cmd):
        if not cmd:
            return self.say('\n' + PROMPT)
        if cmd == 'reboot':                    # the board vanishes, then comes back with a fresh shell
            self.link.drop()
            self.quiet_until, self.greeted, self.inbuf = time.time() + 2.0, False, ''
            self.bench.gcs, self.bench.cal = 0.0, None
            self.bench.boot()                           # the parameters decide again which drivers start
            return
        self.say(cmd + '\n' + self.answer(cmd) + PROMPT)

    def run(self):
        while True:
            data = self.link.read()
            now = time.time()
            if self.scenario == 'mute' or now < self.quiet_until:
                continue
            if now - self.last_hb > 0.5:
                self.mav.heartbeat_send(ML.MAV_TYPE_QUADROTOR, ML.MAV_AUTOPILOT_PX4, 0, 0, ML.MAV_STATE_STANDBY)
                self.last_hb = now
            for m in (self.mav.parse_buffer(data) or []) if data else []:
                if m.get_type() != 'SERIAL_CONTROL':
                    self.bench.message(m, self, now)
                    continue
                if m.device != 10 or m.count == 0:
                    continue
                if not self.greeted:
                    self.say(BANNER)
                    self.greeted = True
                self.inbuf += ''.join(chr(x) for x in m.data[:m.count])
                while '\n' in self.inbuf:
                    cmd, self.inbuf = self.inbuf.split('\n', 1)
                    self.line(cmd.strip())
            self.bench.step(self, now)
            if self.out:
                self.link.write(bytes(self.out))
                del self.out[:]


def main():
    scenario = sys.argv[sys.argv.index('--scenario') + 1] if '--scenario' in sys.argv else 'healthy'
    if scenario not in SCENARIOS:
        raise SystemExit('unknown scenario %s (have: %s)' % (scenario, ', '.join(SCENARIOS)))
    link = PtyLink() if '--pty' in sys.argv else TcpLink()
    print('READY %s' % link.name, flush=True)
    Board(link, scenario).run()


if __name__ == '__main__':
    main()
