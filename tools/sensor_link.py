#!/usr/bin/env python3
"""Backend of the AO-Horizon sensor bench: everything except the window (tools/sensor_bench.py).

One MAVLink connection to the running PX4 over USB. Through it:

  set zero  the calibration QGroundControl runs (MAV_CMD_PREFLIGHT_CALIBRATION), in QGC's order:
            compass -> gyroscope -> accelerometer -> level horizon. PX4 reports the steps in
            STATUSTEXT lines that start with "[cal]"; they are parsed here. It writes CAL_* and
            SENS_BOARD_*_OFF into the board's flash; the old values are saved to a file first.
  readings  per chip, as floats:
            IMU      uORB vehicle_imu_status through the MAVLink shell (mean of every raw sample since
                     the last publication), with the stored calibration applied here the way PX4 does
            compass  uORB sensor_mag (raw) and vehicle_magnetometer (calibrated)
            level    MAVLink ATTITUDE (EKF2)
            baro     MAVLink SCALED_PRESSURE / SCALED_PRESSURE2 (= sensor_baro instance 0 / 1)
  a test    N seconds of those readings -> mean, sigma, min, max, error against a reference value
            -> one row per quantity in results.csv and one PNG.

Why the IMU numbers do not come from the MAVLink IMU streams: SCALED_IMU is int16 (gyro 1 mrad/s =
0.057 deg/s, truncated) and HIGHRES_IMU has the EKF bias estimate already subtracted. `listener`
prints floats with 5 decimals, which makes vehicle_imu (delta angle over 5 ms) too coarse as well;
vehicle_imu_status (rad/s, m/s2) is not.

  python3 tools/sensor_link.py --selftest             no board: parsers, math, statistics, files
  python3 tools/sensor_link.py status                 what PX4 sees and its calibration parameters
  python3 tools/sensor_link.py ports                  what answers on the external ports (I2C scan, GPS UART), driver or not
  python3 tools/sensor_link.py magrot                 which rotation the compass axes need, from gravity (put the board in steep poses meanwhile)
  python3 tools/sensor_link.py cal gyro               one step: mag | gyro | accel | level | airspeed
  python3 tools/sensor_link.py enable range           start a driver that is off by default (airspeed | range | power): sets its
                                                      parameter, saves, reboots the board
  pages for `test`: mag gyro accel level airspeed baro gps range power
  python3 tools/sensor_link.py test accel --secs 10 --qty roll --ref 0 --cond "flat on the table"
  python3 tools/sensor_link.py turn --secs 8 --qty angle_z --ref 90     rotation test (gyro): rest 2 s, then turn
  option: --out DIR   results.csv, plots/, parameter backups (default: the current directory)
"""
import csv, datetime, json, math, os, re, struct, subprocess, sys, tempfile, threading, time
from collections import defaultdict, deque

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sensor_test as st  # noqa: E402  (listener parser and the part table are shared)

G = 9.80665
NAN = float('nan')
PAGES = ['mag', 'gyro', 'accel', 'level', 'airspeed', 'baro', 'gps', 'range', 'power']   # the first five: QGC's calibration order
PAGE_TITLE = {'mag': 'Compass', 'gyro': 'Gyroscope', 'accel': 'Accelerometer', 'level': 'Level Horizon', 'airspeed': 'Airspeed',
              'baro': 'Barometer', 'gps': 'GPS', 'range': 'Rangefinder', 'power': 'Power module'}
EXTERNAL = ('airspeed', 'gps', 'range', 'power')            # plugged into a port, not a chip on the board
EXT_NAME = {'gps': 'GPS', 'extmag': 'compass', 'airspeed': 'airspeed', 'range': 'rangefinder', 'power': 'power'}
# page -> (index of the PREFLIGHT_CALIBRATION parameter, its value): Commander.cpp, PX4 v1.16.2
CAL = {'mag': (2, 1), 'gyro': (1, 1), 'accel': (5, 1), 'level': (5, 2), 'airspeed': (6, 2)}
# uORB topics a page reads through the shell (vehicle_imu_status on the compass and level pages: tilt from gravity)
POLL = {'mag': ['sensor_mag', 'vehicle_magnetometer', 'vehicle_imu_status'], 'gyro': ['vehicle_imu_status', 'sensor_combined'],
        'accel': ['vehicle_imu_status', 'sensor_combined'], 'level': ['vehicle_imu_status'], 'baro': ['sensor_baro'],
        'airspeed': ['differential_pressure', 'airspeed'], 'gps': ['sensor_gps'], 'range': ['distance_sensor'], 'power': ['battery_status']}
# drivers PX4 starts only when a parameter says so: page -> (parameter, value, the part and its port on Rev A)
ENABLE = {'airspeed': ([('SENS_EN_MS4525DO', 1)], 'airspeed MS4525DO บน I2C4 (0x28)'),
          'range': ([('SENS_TFMINI_CFG', 103)], 'TF-Luna / TFmini บน port LIDR (TELEM3)'),
          # the board's default is the INA228 driver (0x45); a module that answers at 0x41 is the INA226 kind
          'power': ([('SENS_EN_INA226', 1), ('SENS_EN_INA228', 0)], 'power module แบบ INA226 บน I2C4 (0x41)')}
ENABLE_NAMES = sorted({n for pairs, _ in ENABLE.values() for n, _ in pairs})
# what the addresses seen by `i2cdetect` are: (bus, address) -> part
I2C_NAME = {(1, 0x0E): 'compass IST8310 ของ GPS module', (1, 0x39): 'ไฟ RGB ของ GPS module', (4, 0x28): 'airspeed MS4525DO',
            (4, 0x45): 'power module INA228', (4, 0x41): 'power module INA226', (4, 0x10): 'TF-Luna (โหมด I2C)'}
EXT_TOPICS = ('sensor_gps', 'sensor_mag', 'differential_pressure', 'distance_sensor', 'battery_status')
CIRCULAR = {'heading', 'yaw', 'yaw_ekf', 'px4_heading'}                    # degrees that wrap at 360
# page -> [(key, label, unit, decimals)], the order of the live table and of the quantity menu
QTY = {
    'mag': [('heading', 'heading แม่เหล็ก (ชดเชยเอียง)', 'deg', 1), ('yaw_ekf', 'yaw จาก EKF2', 'deg', 1),
            ('B', '|B| หลัง set zero', 'gauss', 4), ('x', 'B x', 'gauss', 4), ('y', 'B y', 'gauss', 4), ('z', 'B z', 'gauss', 4),
            ('B_raw', '|B| raw', 'gauss', 4), ('raw_x', 'raw x', 'gauss', 4), ('raw_y', 'raw y', 'gauss', 4), ('raw_z', 'raw z', 'gauss', 4),
            ('px4_heading', 'heading ที่ PX4 ใช้ (หลัง bias อัตโนมัติของ PX4)', 'deg', 1), ('px4_B', '|B| ที่ PX4 ใช้', 'gauss', 4)],
    'gyro': [('x', 'zero-rate x (หลัง set zero)', 'deg/s', 4), ('y', 'zero-rate y', 'deg/s', 4), ('z', 'zero-rate z', 'deg/s', 4),
             ('raw_x', 'raw x', 'deg/s', 4), ('raw_y', 'raw y', 'deg/s', 4), ('raw_z', 'raw z', 'deg/s', 4), ('temp', 'อุณหภูมิ chip', 'degC', 1)],
    'accel': [('roll', 'มุมเอียง roll จาก gravity', 'deg', 2), ('pitch', 'มุมเอียง pitch จาก gravity', 'deg', 2),
              ('norm', '|a|', 'm/s2', 4), ('x', 'a x', 'm/s2', 4), ('y', 'a y', 'm/s2', 4), ('z', 'a z', 'm/s2', 4),
              ('raw_x', 'raw x', 'm/s2', 4), ('raw_y', 'raw y', 'm/s2', 4), ('raw_z', 'raw z', 'm/s2', 4),
              ('noise', 'noise ราย sample (sigma)', 'm/s2', 4), ('temp', 'อุณหภูมิ chip', 'degC', 1)],
    'level': [('roll', 'roll', 'deg', 2), ('pitch', 'pitch', 'deg', 2), ('yaw', 'yaw', 'deg', 1)],
    'baro': [('p', 'ความดัน', 'hPa', 3), ('dh', 'ความสูงจากจุด tare (ISA แบบ PX4)', 'm', 2),
             ('dh_t', 'ความสูงจากจุด tare (แก้อุณหภูมิห้อง)', 'm', 2), ('alt', 'altitude ISA', 'm', 1),
             ('temp', 'อุณหภูมิ chip', 'degC', 2), ('dp', 'BARO1 - BARO2', 'Pa', 1)],
    'airspeed': [('dp', 'ความดันต่าง หลัง set zero', 'Pa', 2), ('dp_raw', 'ความดันต่าง raw', 'Pa', 2), ('ias', 'indicated airspeed (PX4)', 'm/s', 2),
                 ('tas', 'true airspeed (PX4)', 'm/s', 2), ('temp', 'อุณหภูมิ sensor', 'degC', 1)],
    'gps': [('north', 'ไปทางเหนือ จากจุดอ้างอิง', 'm', 2), ('east', 'ไปทางตะวันออก จากจุดอ้างอิง', 'm', 2), ('dist', 'ระยะราบจากจุดอ้างอิง', 'm', 2),
            ('alt', 'altitude MSL', 'm', 2), ('lat', 'latitude', 'deg', 7), ('lon', 'longitude', 'deg', 7), ('sats', 'ดาวเทียมที่ใช้', 'ดวง', 0),
            ('fix', 'fix type (3 = 3D)', '-', 0), ('hdop', 'HDOP', '-', 2), ('eph', 'ความแม่นแนวราบที่ GPS รายงาน', 'm', 2),
            ('epv', 'ความแม่นแนวดิ่งที่ GPS รายงาน', 'm', 2), ('speed', 'ground speed', 'm/s', 2)],
    'range': [('dist', 'ระยะที่วัดได้', 'm', 3), ('quality', 'signal quality', '%', 0)],
    'power': [('v', 'แรงดัน', 'V', 3), ('i', 'กระแส', 'A', 3), ('w', 'กำลัง', 'W', 2)],
}
TURN_QTY = [('angle_x', 'มุมที่หมุนรอบ x (integrate gyro)', 'deg', 2), ('angle_y', 'มุมที่หมุนรอบ y', 'deg', 2),
            ('angle_z', 'มุมที่หมุนรอบ z', 'deg', 2), ('d_roll', 'roll ที่เปลี่ยน (EKF2)', 'deg', 2),
            ('d_pitch', 'pitch ที่เปลี่ยน (EKF2)', 'deg', 2), ('d_yaw', 'yaw ที่เปลี่ยน (EKF2)', 'deg', 2),
            ('still_x', 'อัตราตอนนิ่งก่อนหมุน x (หักออกแล้ว)', 'deg/s', 4), ('still_y', 'อัตราตอนนิ่งก่อนหมุน y', 'deg/s', 4),
            ('still_z', 'อัตราตอนนิ่งก่อนหมุน z', 'deg/s', 4)]
STILL_S, STILL_LIMIT = 1.5, 0.3      # rotation test: the first 1.5 s must be at rest (sigma below 0.3 deg/s per axis)
CHIPS = {'mag': ['MAG', 'EXT'], 'gyro': ['IMU1', 'IMU2', 'PX4'], 'accel': ['IMU1', 'IMU2', 'PX4'], 'level': ['EKF'],
         'baro': ['BARO1', 'BARO2', 'DIFF'], 'airspeed': ['ASPD'], 'gps': ['GPS'], 'range': ['LIDAR'], 'power': ['PM']}
CHIP_NOTE = {'PX4': 'IMU ที่ PX4 เลือกใช้ (sensor_combined)', 'EXT': 'compass ภายนอก', 'EKF': 'attitude จาก EKF2',
             'DIFF': 'ผลต่างของ baro 2 ตัว', 'ASPD': 'differential pressure (pitot)', 'GPS': 'GNSS บน port GPS1',
             'LIDAR': 'distance sensor', 'PM': 'power module (INA228 / INA226)'}
INFO_TH = [('Ensure sensor is not measuring wind', 'บังลมที่ pitot ไว้ ห้ามมีลมเข้า แล้วรอ'), ('Offset of', 'วัด offset เสร็จ'),
           ('Blow into front of pitot', 'เป่าลมเข้าด้านหน้า pitot โดยไม่แตะท่อ'), ('Create air pressure', 'เป่าให้แรงขึ้น (ต้องเกิน 50 Pa)'),
           ('Positive pressure: OK', 'ทิศของแรงดันถูกต้อง'), ('Negative pressure difference', 'แรงดันติดลบ: ท่อ static กับ dynamic สลับกัน'),
           ('Swap static and dynamic', 'สลับท่อ static กับ dynamic หรือกำหนด SENS_DPRES_REV')]
SIDE_TH = {'down': 'วางราบ ด้าน top ขึ้น', 'up': 'คว่ำ ด้าน top ลง', 'front': 'ตั้งบอร์ด หัว (ลูกศร) ชี้ลง',
           'back': 'ตั้งบอร์ด หัว (ลูกศร) ชี้ขึ้น', 'left': 'ตะแคง ขอบซ้ายลง', 'right': 'ตะแคง ขอบขวาลง'}
SIDES = ['down', 'up', 'front', 'back', 'left', 'right']
COMPASS_TH = ['เหนือ', 'ตะวันออกเฉียงเหนือ', 'ตะวันออก', 'ตะวันออกเฉียงใต้', 'ใต้', 'ตะวันตกเฉียงใต้', 'ตะวันตก', 'ตะวันตกเฉียงเหนือ']
ACK_TEXT = {1: 'PX4 ไม่ว่าง (TEMPORARILY_REJECTED)', 2: 'PX4 ปฏิเสธ (DENIED)', 3: 'firmware ไม่รองรับคำสั่งนี้ (UNSUPPORTED)',
            4: 'PX4 ทำคำสั่งไม่สำเร็จ (FAILED)'}
FAIL_TH = [('timeout: no motion', 'ไม่พบการขยับ/การวางนิ่งภายใน 90 วินาที'), ('motion', 'บอร์ดขยับระหว่างวัด ต้องวางนิ่ง'),
           ('excess roll', 'บอร์ดเอียง roll มากเกินไปสำหรับ Level Horizon'), ('excess pitch', 'บอร์ดเอียง pitch มากเกินไปสำหรับ Level Horizon'),
           ('No mags found', 'PX4 ไม่เห็น compass'), ('No gyros found', 'PX4 ไม่เห็น gyro'), ('requires rotation', 'ต้องหมุนบอร์ดระหว่างเก็บข้อมูล compass'),
           ('attitude estimator not running', 'EKF2 ยังไม่ทำงาน (ต้องมี IMU ที่อ่านได้)'), ('check rotation', 'แกนของ IMU ไม่ตรงกับท่าที่วาง: ตรวจค่า rotation ใน firmware'),
           ('reading sensor', 'อ่าน sensor ไม่ได้ระหว่าง calibrate'), ('set parameters', 'เขียน parameter ไม่สำเร็จ')]


# ---------------------------------------------------------------- pure helpers
def arr(raw):
    """'[a, b, c]' of a listener line -> list of floats."""
    out = []
    for x in (raw or '').strip().strip('[]').split(','):
        try:
            out.append(float(x))
        except ValueError:
            pass
    return out


def param_number(value, ptype):
    """The number in a PARAM_VALUE: PX4 sends an INT32 parameter as its bits inside the float field."""
    return float(struct.unpack('<i', struct.pack('<f', value))[0]) if ptype == 6 else float(value)


def param_names():
    """What the four calibrations write (4 slots per sensor type), read by name over the MAVLink
    parameter protocol: `param show` prints only 4 decimals, too coarse for a gyro offset in rad/s."""
    names = ['SENS_BOARD_ROT', 'SENS_BOARD_X_OFF', 'SENS_BOARD_Y_OFF', 'SENS_BOARD_Z_OFF', 'SENS_DPRES_OFF']
    for i in range(4):
        for kind, scale in (('GYRO', False), ('ACC', True), ('MAG', True)):
            names.append('CAL_%s%d_ID' % (kind, i))
            names += ['CAL_%s%d_%sOFF' % (kind, i, a) for a in 'XYZ']
            if scale:
                names += ['CAL_%s%d_%sSCALE' % (kind, i, a) for a in 'XYZ']
            if kind == 'MAG':
                names += ['CAL_MAG%d_%sODIAG' % (i, a) for a in 'XYZ']
    return names


def dcm(roll, pitch, yaw):
    """Rotation matrix of 3-2-1 Euler angles in radians (same convention as PX4 matrix::Dcm)."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return [[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
            [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
            [-sp, sr * cp, cr * cp]]


def mv(M, v):
    return [sum(M[i][j] * v[j] for j in range(3)) for i in range(3)]


def tv(M, v):
    return [sum(M[j][i] * v[j] for j in range(3)) for i in range(3)]


def vnorm(v):
    return math.sqrt(sum(c * c for c in v))


def tilt(a):
    """Roll and pitch in degrees from the specific force an accelerometer reads at rest (FRD axes)."""
    return math.degrees(math.atan2(-a[1], -a[2])), math.degrees(math.atan2(a[0], math.hypot(a[1], a[2])))


def heading(m, roll, pitch):
    """Magnetic heading 0..360 deg from a field vector in FRD body axes, levelled with roll/pitch (rad)."""
    lv = mv(dcm(roll, pitch, 0.0), m)
    return math.degrees(math.atan2(-lv[1], lv[0])) % 360.0


def north_east(lat, lon, lat0, lon0):
    """Metres north and east of (lat0, lon0): local tangent plane on the WGS-84 ellipsoid, fine below a few km."""
    a, e2 = 6378137.0, 0.00669437999014
    w = math.sqrt(1.0 - e2 * math.sin(math.radians(lat0)) ** 2)
    return math.radians(lat - lat0) * a * (1.0 - e2) / w ** 3, math.radians(lon - lon0) * a / w * math.cos(math.radians(lat0))


def from_gravity(f):
    """Body-to-world (north, east, down) rotation matrix of a board at rest, from the specific force its
    accelerometer reads. An accelerometer cannot know the heading: the nose is put towards north (the top
    side, when the nose points straight up or down)."""
    n = vnorm(f)
    if not n > 1e-6:
        return None
    d = [-c / n for c in f]                                    # world down, in body axes
    ref = [1.0, 0.0, 0.0] if abs(d[0]) < 0.9 else [0.0, 0.0, -1.0]
    dot = sum(r * c for r, c in zip(ref, d))
    north = [r - dot * c for r, c in zip(ref, d)]
    k = vnorm(north)
    north = [c / k for c in north]
    return [north, [d[1] * north[2] - d[2] * north[1], d[2] * north[0] - d[0] * north[2], d[0] * north[1] - d[1] * north[0]], d]


def down_side(f):
    """PX4's name for the pose (commander/calibration_routines.cpp, 5 m/s2 tolerance), None between poses."""
    for name, axis, sign in (('back', 0, 1), ('front', 0, -1), ('left', 1, 1), ('right', 1, -1), ('up', 2, 1), ('down', 2, -1)):
        if all(abs(f[i] - (sign * G if i == axis else 0.0)) < 5.0 for i in range(3)):
            return name
    return None


# PX4's sensor rotations that are multiples of 90 degrees: (id, name, roll, pitch, yaw), from lib/conversion/rotation.h v1.16.2
PX4_ROT = [(0, 'ROTATION_NONE', 0, 0, 0), (2, 'ROTATION_YAW_90', 0, 0, 90), (4, 'ROTATION_YAW_180', 0, 0, 180), (6, 'ROTATION_YAW_270', 0, 0, 270),
           (8, 'ROTATION_ROLL_180', 180, 0, 0), (10, 'ROTATION_ROLL_180_YAW_90', 180, 0, 90), (12, 'ROTATION_PITCH_180', 0, 180, 0),
           (14, 'ROTATION_ROLL_180_YAW_270', 180, 0, 270), (16, 'ROTATION_ROLL_90', 90, 0, 0), (18, 'ROTATION_ROLL_90_YAW_90', 90, 0, 90),
           (20, 'ROTATION_ROLL_270', 270, 0, 0), (22, 'ROTATION_ROLL_270_YAW_90', 270, 0, 90), (24, 'ROTATION_PITCH_90', 0, 90, 0),
           (25, 'ROTATION_PITCH_270', 0, 270, 0), (26, 'ROTATION_PITCH_180_YAW_90', 0, 180, 90), (27, 'ROTATION_PITCH_180_YAW_270', 0, 180, 270),
           (28, 'ROTATION_ROLL_90_PITCH_90', 90, 90, 0), (29, 'ROTATION_ROLL_180_PITCH_90', 180, 90, 0), (30, 'ROTATION_ROLL_270_PITCH_90', 270, 90, 0),
           (31, 'ROTATION_ROLL_90_PITCH_180', 90, 180, 0), (32, 'ROTATION_ROLL_270_PITCH_180', 270, 180, 0),
           (33, 'ROTATION_ROLL_90_PITCH_270', 90, 270, 0), (34, 'ROTATION_ROLL_180_PITCH_270', 180, 270, 0),
           (35, 'ROTATION_ROLL_270_PITCH_270', 270, 270, 0), (36, 'ROTATION_ROLL_90_PITCH_180_YAW_90', 90, 180, 90),
           (37, 'ROTATION_ROLL_90_YAW_270', 90, 0, 270)]


def axis_maps():
    """Every way to map sensor axes onto board axes with signs: {matrix: (PX4 rotation id or None, name)}. The 24
    rotations carry their PX4 name; the 24 mirror images cannot be set as a rotation and would mean the driver
    has an axis sign wrong."""
    import itertools
    out = {}
    for rid, name, r, p, y in PX4_ROT:
        key = tuple(tuple(int(round(c)) for c in row) for row in dcm(math.radians(r), math.radians(p), math.radians(y)))
        out.setdefault(key, (rid, name))
    for perm in itertools.permutations(range(3)):
        for sg in itertools.product((1, -1), repeat=3):
            key = tuple(tuple(sg[i] if perm[i] == j else 0 for j in range(3)) for i in range(3))
            out.setdefault(key, (None, 'mirror: ' + ' '.join('%s=%s%s' % ('xyz'[i], '-' if sg[i] < 0 else '', 'xyz'[perm[i]]) for i in range(3))))
    return out


def mag_rotation(pairs):
    """Which mapping of the compass axes fits the accelerometer, without knowing where north is. Gravity and the
    magnetic field are both fixed in the room, so the component of the field along the measured "up" is the same
    number in every attitude of the board, but only if the compass axes are the board's axes. pairs = [(accel
    xyz, compass xyz)] with the board at rest in steep poses about both axes. Returns [(spread of that component
    in gauss, PX4 rotation id or None, name, its mean)], best first, and the smaller tilt coverage (0..1)."""
    out = []
    for M, (rid, name) in axis_maps().items():
        s = stats([sum(a[i] / vnorm(a) * c for i, c in enumerate(mv(M, mag))) for a, mag in pairs])
        out.append((s['std'], rid, name, s['mean']))
    tilt_spread = min(stats([a[i] / vnorm(a) for a, _ in pairs])['std'] for i in (0, 1)) if len(pairs) > 2 else 0.0
    # a map and its negative fit equally well; the one that makes the field point up is not the answer north of
    # the magnetic equator (Thailand: the field dips down by about 10 degrees), so those go last
    return sorted(out, key=lambda r: (r[3] > 0, r[0])), tilt_spread


def alt_isa(p_pa):
    """Pressure altitude the way PX4 computes it (ISA, sea level 101325 Pa)."""
    return 44330.77 * (1.0 - (p_pa / 101325.0) ** 0.190263)


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def stats(vals, circular=False):
    vals = [v for v in vals if v == v]
    n = len(vals)
    if n == 0:
        return dict(n=0, mean=NAN, std=NAN, min=NAN, max=NAN)
    if circular:
        mean = math.degrees(math.atan2(sum(math.sin(math.radians(v)) for v in vals), sum(math.cos(math.radians(v)) for v in vals))) % 360.0
        dev = [wrap180(v - mean) for v in vals]
        lo, hi = mean + min(dev), mean + max(dev)
    else:
        mean = sum(vals) / n
        dev = [v - mean for v in vals]
        lo, hi = min(vals), max(vals)
    std = math.sqrt(sum(d * d for d in dev) / (n - 1)) if n > 1 else NAN
    return dict(n=n, mean=mean, std=std, min=lo, max=hi)


def cal_event(text):
    """One STATUSTEXT line -> (kind, value). Texts: commander/calibration_messages.h and *_calibration.cpp."""
    t = text.replace('\t', ' ').strip()
    for kind, pat in (('started', r'\[cal\] calibration started: \d+ (\w+)'), ('progress', r'\[cal\] progress <(\d+)>'),
                      ('detected', r'\[cal\] (\w+) orientation detected'), ('side_done', r'\[cal\] (\w+) side done'),
                      ('pending', r'\[cal\] pending:(.*)'), ('done', r'\[cal\] calibration done: (\w+)'),
                      ('failed', r'\[cal\] calibration failed: (.*)'), ('measuring', r'\[cal\] Hold still, measuring (\w+) side'),
                      ('side_result', r'\[cal\] (\w+) side result: (.*)')):
        m = re.match(pat, t)
        if m:
            v = m.group(1).strip()
            return kind, (int(v) if kind == 'progress' else v.split() if kind == 'pending' else v)
    if t.startswith('[cal] calibration cancelled'):
        return 'cancelled', None
    if t.startswith('[cal] Rotate vehicle'):
        return 'rotate', None
    if t.startswith('[cal] hold vehicle still'):
        return 'hold', None
    return ('info', t[5:].strip()) if t.startswith('[cal]') else ('text', t)


def cal_phase(c):
    """Where a calibration stands, as one word a picture can show: wait, pose (put the board as one of the
    six pictures), still, rotate, cover (the pitot), blow, done, fail."""
    if c['state'] in ('done', 'failed'):
        return 'done' if c['state'] == 'done' else 'fail'
    if c['state'] != 'running':
        return 'wait'
    if c['page'] in ('gyro', 'level'):
        return 'still'
    if c['page'] == 'airspeed':
        return 'blow' if c.get('blow') else 'cover'
    last = c.get('last')
    return 'rotate' if last == 'rotate' else 'still' if last in ('detected', 'measuring', 'side_result') else 'pose'


def fail_th(reason):
    for key, th in FAIL_TH:
        if key.lower() in reason.lower():
            return th
    return reason


class CalParams:
    """The calibration PX4 has stored, applied the way lib/sensor_calibration does:
    gyro  = R * (raw - offset)        accel = R * ((raw - offset) .* scale)
    R = Dcm(Euler(SENS_BOARD_X_OFF, Y_OFF, Z_OFF)) * board rotation. vehicle_imu_status publishes R * raw."""

    def __init__(self, params):
        self.p = params
        self.R = dcm(*[math.radians(params.get('SENS_BOARD_%s_OFF' % a, 0.0)) for a in 'XYZ'])
        self.exact = int(params.get('SENS_BOARD_ROT', 0)) == 0      # other board rotations are not modelled here

    def slot(self, kind, device_id):
        if device_id == device_id and device_id:
            for i in range(4):
                if int(self.p.get('CAL_%s%d_ID' % (kind, i), 0)) == int(device_id):
                    return i
        return None

    def gyro(self, device_id, mean):
        i = self.slot('GYRO', device_id)
        off = [self.p.get('CAL_GYRO%d_%sOFF' % (i, a), 0.0) for a in 'XYZ'] if i is not None else [0.0, 0.0, 0.0]
        return [m - o for m, o in zip(mean, mv(self.R, off))]

    def accel(self, device_id, mean):
        i = self.slot('ACC', device_id)
        off = [self.p.get('CAL_ACC%d_%sOFF' % (i, a), 0.0) for a in 'XYZ'] if i is not None else [0.0, 0.0, 0.0]
        scale = [self.p.get('CAL_ACC%d_%sSCALE' % (i, a), 1.0) for a in 'XYZ'] if i is not None else [1.0, 1.0, 1.0]
        return mv(self.R, [(r - o) * s for r, o, s in zip(tv(self.R, mean), off, scale)])

    def mag(self, device_id, raw):
        """Compass as the stored calibration alone makes it: R * (S * (raw - offset)), S = the scales with the
        off-diagonal terms. PX4's vehicle_magnetometer is this MINUS a bias it estimates by itself while
        disarmed (mag_bias_estimator, from the gyro), so the two differ whenever that estimate is not zero."""
        i = self.slot('MAG', device_id)
        if i is None:
            return mv(self.R, raw)
        g = lambda what, d: [self.p.get('CAL_MAG%d_%s%s' % (i, a, what), d) for a in 'XYZ']
        off, sc, od = g('OFF', 0.0), g('SCALE', 1.0), g('ODIAG', 0.0)
        v = [r - o for r, o in zip(raw, off)]
        return mv(self.R, mv([[sc[0], od[0], od[1]], [od[0], sc[1], od[2]], [od[1], od[2], sc[2]]], v))

    def zero_state(self, page, ids):
        """What PX4 holds for this sensor type: 'stored', 'offset only' or 'no'. PX4 gives a new sensor a
        slot (CAL_x_ID) by itself and, with SENS_IMU_AUTOCAL / SENS_MAG_AUTOCAL, fills in offsets from its
        own bias estimates (seen on Rev A, 2026-12-23), so an ID alone means nothing. Offsets with every scale
        at 1 can be either: PX4 only stores a new scale when it differs from the old one by more than 0.01, and
        the owner's six-side accel calibration left all three at exactly 1."""
        if page == 'level':
            return 'stored' if any(abs(self.p.get('SENS_BOARD_%s_OFF' % a, 0.0)) > 1e-6 for a in 'XY') else 'no'
        kind = {'mag': 'MAG', 'gyro': 'GYRO', 'accel': 'ACC'}.get(page)
        slots = [i for i in (self.slot(kind, d) for d in ids) if i is not None] if kind else []
        off = any(abs(self.p.get('CAL_%s%d_%sOFF' % (kind, i, a), 0.0)) > 1e-9 for i in slots for a in 'XYZ')
        scale = any(abs(self.p.get('CAL_%s%d_%sSCALE' % (kind, i, a), 1.0) - 1.0) > 1e-9 for i in slots for a in 'XYZ')
        return 'stored' if scale or (off and kind == 'GYRO') else 'offset only' if off else 'no'


# ---------------------------------------------------------------- files
CSV_COLS = ['time', 'test_no', 'sensor', 'chip', 'quantity', 'unit', 'condition', 'duration_s', 'n', 'rate_hz',
            'mean', 'std', 'min', 'max', 'reference', 'error', 'error_pct', 'zero_set', 'plot']
SERIES = ['#257de0', '#f47230', '#00b894']                  # categorical slots 1-3, validated as a set on white
INK, INK2, GRID, AXIS = '#191919', '#666666', '#e7e7e7', '#c2c2c2'


def fnum(v, digits=8):
    return '' if v is None or v != v else ('%.*g' % (digits, v))


def decimals_of(page, qty):
    for k, _, _, d in QTY.get(page, []) + TURN_QTY:
        if k == qty:
            return d
    return 4


def fx(v, page, qty, extra=2):
    """A value of this quantity as fixed-point text (its display decimals + extra), '' for none."""
    return '' if v is None or v != v else '%.*f' % (decimals_of(page, qty) + extra, v)


def unit_of(page, qty):
    for k, _, u, _ in QTY.get(page, []) + TURN_QTY:
        if k == qty:
            return u
    return ''


def label_of(page, qty):
    for k, lab, _, _ in QTY.get(page, []) + TURN_QTY:
        if k == qty:
            return lab
    return qty


def plot_png(path, title, unit, traces, ref=None, final=False, dec=4):
    """One time-series figure. traces = [(name, [t], [v])]. Returns False when matplotlib is missing."""
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    plt.rcParams['font.family'] = ['Noto Sans Thai', 'DejaVu Sans']
    fig, ax = plt.subplots(figsize=(8.0, 4.2), dpi=130)
    fig.patch.set_facecolor('white')
    for i, (name, ts, vs) in enumerate(traces[:3]):
        s = stats(vs)
        lab = ('%s   final %.*f' % (name, dec, vs[-1]) if final else
               '%s   mean %.*f   sigma %.*f' % (name, dec, s['mean'], dec, s['std']) if len(vs) > 1 else name)
        ax.plot(ts, vs, color=SERIES[i], linewidth=2, solid_capstyle='round', solid_joinstyle='round', label=lab,
                marker='o' if len(vs) < 60 else None, markersize=4, markeredgecolor='white', markeredgewidth=1)
    if ref is not None:
        ax.axhline(ref, color=INK2, linewidth=1.5, dashes=(6, 4), zorder=1)
        ax.annotate('reference\n%.*f' % (dec, ref), xy=(1.0, ref), xycoords=('axes fraction', 'data'), xytext=(6, 0),
                    textcoords='offset points', ha='left', va='center', color=INK2, fontsize=9, annotation_clip=False)
    ax.set_title(title, loc='left', color=INK, fontsize=12, pad=10)
    ax.set_xlabel('time (s)', color=INK2, fontsize=9)
    ax.set_ylabel(unit, color=INK2, fontsize=9)
    ax.grid(True, color=GRID, linewidth=1)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=INK2, labelsize=9, length=0)
    ax.ticklabel_format(useOffset=False, axis='y')
    ax.margins(x=0.01, y=0.15)
    if len(traces) > 1 or len(traces[0][2]) > 1:
        ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.16), ncol=1, frameon=False, fontsize=9, labelcolor=INK)
    fig.savefig(path, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    return True


def plot_file(**kw):
    """plot_png, in a process of its own when GTK is loaded in this one. matplotlib's bundled text
    libraries and the system ones GTK brings in do not mix: with GTK imported first the text sizes come
    out as garbage and savefig dies ("Image size of 380553x10099969 pixels", std::bad_alloc; seen
    2026-12-23 with matplotlib 3.11 and GTK 3.24). A fresh interpreter never has both."""
    if 'gi' not in sys.modules:
        return plot_png(**kw)
    with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False, encoding='utf-8') as f:
        json.dump(kw, f)
    try:
        r = subprocess.run([sys.executable, os.path.abspath(__file__), '--plot', f.name], stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL, timeout=120)
        return r.returncode == 0 and os.path.exists(kw['path'])
    except (OSError, subprocess.TimeoutExpired):
        return False
    finally:
        os.unlink(f.name)


class Session:
    """The output folder: results.csv (appended), plots/, parameter backups, calibration log."""

    def __init__(self, out):
        self.out = os.path.abspath(out)
        os.makedirs(os.path.join(self.out, 'plots'), exist_ok=True)
        self.csv = os.path.join(self.out, 'results.csv')
        self.rows, self.no, self.backup = [], 0, None
        if os.path.exists(self.csv):
            with open(self.csv, newline='', encoding='utf-8-sig') as f:
                self.rows = list(csv.DictReader(f))
            self.no = max([int(r['test_no']) for r in self.rows if (r.get('test_no') or '').isdigit()] or [0])

    def stamp(self):
        return datetime.datetime.now().strftime('%Y%m%d_%H%M%S')

    def backup_params(self, text):
        self.backup = os.path.join(self.out, 'params_backup_%s.txt' % self.stamp())
        with open(self.backup, 'w', encoding='utf-8') as f:
            f.write('# CAL_* and SENS_BOARD_* as they were before the first set zero of this session\n' + text)
        return self.backup

    def log_cal(self, text):
        with open(os.path.join(self.out, 'cal_log_%s.txt' % datetime.date.today().strftime('%Y%m%d')), 'a', encoding='utf-8') as f:
            f.write(text.rstrip('\n') + '\n')

    def save_test(self, page, data, secs, qty=None, ref=None, cond='', zero='', final=False):
        """data = {(chip, quantity): [(t, value)]}. Every quantity gets a row; `qty` is the one compared with
        `ref` and drawn. final=True: the value of a row is the last sample (an accumulated angle)."""
        self.no += 1
        now = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        t0 = min([s[0][0] for s in data.values() if s] or [0.0])
        order = {k: i for i, (k, _, _, _) in enumerate(QTY.get(page, []) + TURN_QTY)}
        traces, plot = [], ''
        if qty:
            for chip in CHIPS[page] + ['PX4', 'EKF']:
                s = data.get((chip, qty))
                if s and chip not in [t[0] for t in traces]:
                    traces.append((chip, [t - t0 for t, _ in s], [v for _, v in s]))
            if traces:
                name = '%03d_%s_%s.png' % (self.no, page, qty)
                title = '%s: %s%s' % (PAGE_TITLE[page], qty, ('   ' + cond) if cond else '')
                if plot_file(path=os.path.join(self.out, 'plots', name), title=title, unit=unit_of(page, qty), traces=traces, ref=ref,
                             final=final, dec=decimals_of(page, qty) + 1):
                    plot = 'plots/' + name
        new = []
        for (chip, q) in sorted(data, key=lambda k: (order.get(k[1], 99), k[0])):
            s = data[(chip, q)]
            if not s:
                continue
            vals = [v for _, v in s]
            st_ = stats(vals, q in CIRCULAR)
            span = s[-1][0] - s[0][0]
            mean = vals[-1] if final else st_['mean']
            row = dict(time=now, test_no=self.no, sensor=page, chip=chip, quantity=q, unit=unit_of(page, q), condition=cond,
                       duration_s='%.1f' % secs, n=st_['n'], rate_hz='%.1f' % ((st_['n'] - 1) / span) if span > 0 else '',
                       mean=fx(mean, page, q), std='' if final else fx(st_['std'], page, q), min=fx(st_['min'], page, q),
                       max=fx(st_['max'], page, q), reference='', error='', error_pct='', zero_set=zero, plot=plot if q == qty else '')
            if q == qty and ref is not None and mean == mean:
                err = wrap180(mean - ref) if q in CIRCULAR else mean - ref
                row.update(reference=fx(ref, page, q), error=fx(err, page, q), error_pct='%.3f' % (100.0 * err / ref) if abs(ref) > 1e-9 else '')
            new.append({k: str(v) for k, v in row.items()})
        fresh = not os.path.exists(self.csv)
        with open(self.csv, 'a', newline='', encoding='utf-8-sig' if fresh else 'utf-8') as f:
            w = csv.DictWriter(f, fieldnames=CSV_COLS)
            if fresh:
                w.writeheader()
            w.writerows(new)
        self.rows += new
        return new, (os.path.join(self.out, plot) if plot else None)


# ---------------------------------------------------------------- the link
class LinkError(Exception):
    pass


class Link:
    STREAM_ID = {'ATTITUDE': 30, 'HIGHRES_IMU': 105, 'SCALED_PRESSURE': 29, 'SCALED_PRESSURE2': 137}

    def __init__(self, port=None, session=None):
        self.port, self.session = port, session
        self.lock = threading.RLock()                       # series, latest values
        self._tx, self._sh = threading.Lock(), threading.Lock()
        self._rx, self._rx_cv = '', threading.Condition()
        self._pv, self._pv_cv, self._chunks, self.params_text, self._stamp = {}, threading.Condition(), {}, '', {}
        self.series = defaultdict(lambda: deque(maxlen=60000))      # (page, chip, quantity) -> (host time, value)
        self.params, self.cal = {}, CalParams({})
        self.seen, self.ids, self.detail = {}, {}, {}                # part key -> bool / device id / text
        self.baro_inst, self.baro_last, self.tare, self.room_c = {}, {}, {}, 30.0
        self.att, self.topics, self.calstate, self.rot = None, [], None, None
        self.count, self.log = defaultdict(int), deque(maxlen=300)
        self.last_hb, self.armed, self.error, self.version = 0.0, False, None, ''
        self.cal_done, self.shell_fail, self._stop, self.mav = set(), 0, False, None
        self.ext, self.cfg, self.gps0, self.tilt_acc = {}, {}, None, None   # externals last seen, driver parameters, GPS origin, tilt from gravity
        self.i2c, self.gps_uart, self._ext_t = {}, None, 0.0                # what answers on the external ports

    # ---- connection
    def open(self, wait=15):
        import mavsh
        from pymavlink import mavutil
        self.ml = mavutil.mavlink
        port = self.port or mavsh.find_port()
        if not port:
            raise LinkError('ไม่พบบอร์ดบน USB: เสียบสาย USB-C (สาย data) รอ 15 วินาที แล้วกดเชื่อมต่ออีกครั้ง')
        try:
            self.mav = mavutil.mavlink_connection(port, autoreconnect=False, baud=57600, source_system=255)
        except Exception as e:
            raise LinkError('เปิด %s ไม่ได้ (%s): ปิด QGroundControl หรือโปรแกรม serial อื่นก่อน' % (port, e))
        self.port = port

        def gone():                                         # a TCP link (the simulated board) closed by the other side:
            raise ConnectionError('closed by the board')    # pymavlink would print "EOF on TCP socket" without end
        if hasattr(self.mav, 'handle_eof'):
            self.mav.handle_eof = self.mav.handle_disconnect = gone
        try:
            self._hb()
            beat, end = None, time.time() + wait
            while beat is None and time.time() < end:
                try:
                    beat = self.mav.wait_heartbeat(timeout=max(0.2, end - time.time()))
                except TypeError:                           # pymavlink's own fault on messages with an instance id
                    continue                                # (BATTERY_STATUS, DISTANCE_SENSOR); the next read is fine
        except Exception as e:                              # pyserial: "device disconnected or multiple access on port"
            self.close()
            raise LinkError('อ่าน %s ไม่ได้ (%s): มีโปรแกรมอื่นใช้ port นี้อยู่ (หน้าต่าง Sensor Test อีกบาน หรือ QGroundControl) หรือสายหลุด'
                            % (port, str(e)[:80]))
        if beat is None:
            self.close()
            raise LinkError('บอร์ดที่ %s ไม่ตอบ (ไม่มี MAVLink heartbeat ใน %d วินาที): ถอด USB เสียบใหม่ รอ 15 วินาที' % (port, wait))
        self.tsys, self.last_hb = self.mav.target_system or 1, time.time()
        threading.Thread(target=self._io, daemon=True).start()
        self._send_serial('\n')
        time.sleep(0.8)
        self.shell('echo link-sync', 6)
        for name, hz in (('SCALED_PRESSURE', 20), ('SCALED_PRESSURE2', 20), ('ATTITUDE', 50), ('HIGHRES_IMU', 50)):
            self.set_rate(name, hz)
        try:
            self.scan()
        except Exception:                                   # do not leave a reader thread on a port nobody owns
            self.close()
            raise
        threading.Thread(target=self._poll, daemon=True).start()
        return self

    def close(self):
        self._stop = True
        try:
            if self.mav is not None:
                with self._tx:
                    self.mav.mav.serial_control_send(10, 0, 0, 0, 0, [0] * 70)
                time.sleep(0.05)
                self.mav.close()
        except Exception:
            pass

    def alive(self):
        return self.error is None and not self._stop and time.time() - self.last_hb < 4.0

    def _hb(self):
        with self._tx:
            self.mav.mav.heartbeat_send(self.ml.MAV_TYPE_GCS, self.ml.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def _send_serial(self, text):
        while text:
            chunk, text = text[:70], text[70:]
            with self._tx:
                self.mav.mav.serial_control_send(10, self.ml.SERIAL_CONTROL_FLAG_EXCLUSIVE | self.ml.SERIAL_CONTROL_FLAG_RESPOND,
                                                 0, 0, len(chunk), [ord(c) for c in chunk] + [0] * (70 - len(chunk)))

    def command(self, cmd, params, confirmation=0):
        p = list(params) + [0] * (7 - len(params))
        with self._tx:
            self.mav.mav.command_long_send(self.tsys, 1, cmd, confirmation, *p)

    def set_rate(self, name, hz):
        self.command(self.ml.MAV_CMD_SET_MESSAGE_INTERVAL, [self.STREAM_ID[name], 1e6 / hz])

    def shell(self, cmd, timeout=10):
        """Run one NSH command through the MAVLink shell; return its output (without echo and prompt)."""
        with self._sh:
            with self._rx_cv:
                self._rx = ''
            self._send_serial(cmd + '\n')
            end = time.time() + timeout
            with self._rx_cv:
                while True:
                    text = self._rx.replace('\x1b[K', '').replace('\r', '')
                    if cmd in text:
                        tail = text.split(cmd, 1)[1]
                        if tail.rstrip().endswith('nsh>'):
                            return tail[:tail.rstrip().rindex('nsh>')]
                    left = end - time.time()
                    if left <= 0 or self._stop or self.error:
                        raise LinkError('PX4 ไม่ตอบคำสั่ง "%s" ใน %d วินาที' % (cmd, timeout))
                    self._rx_cv.wait(min(left, 0.2))

    # ---- threads
    def _io(self):
        last = 0.0
        while not self._stop and not self.error:
            now = time.time()
            if now - self.last_hb > 6.0:
                self.error = 'การเชื่อมต่อหลุด (บอร์ดไม่ส่งข้อมูล)'
                break
            try:
                if now - last > 1.0:
                    self._hb()
                    last = now
                m = self.mav.recv_match(blocking=True, timeout=0.05)
            except TypeError:                               # pymavlink's bookkeeping of instance messages, not the link
                continue
            except Exception as e:
                self.error = 'การเชื่อมต่อหลุด (%s)' % e
                break
            if m is not None:
                try:
                    self._dispatch(m, time.time())
                except Exception as e:                      # a malformed message must not end the thread
                    self.log.append('dispatch %s: %s' % (m.get_type(), e))
            self._cal_watch(now)

    def _poll(self):
        while not self._stop and not self.error:
            if not self.topics:                             # reading goes on during a calibration: `listener` only
                time.sleep(0.1)                             # looks at uORB, and the picture of the board is needed then
                continue
            began = time.time()
            due = began - self._ext_t > 8.0                 # every 8 s: is anything new plugged in, is anything gone
            if due:
                self._ext_t = began
            for t in list(self.topics) + ([x for x in EXT_TOPICS if x not in self.topics] if due else []):
                try:
                    parsed = st.parse_listener(self.shell('listener ' + t, 4))
                    stamp = tuple(f.get('timestamp', '').split(' ')[0] for f in parsed.values())
                    if stamp != self._stamp.get(t):          # the same publication read twice is one sample, not two
                        self._stamp[t] = stamp
                        self.on_topic(t, parsed, time.time())
                    self.shell_fail = 0
                except LinkError:
                    self.shell_fail += 1
                    time.sleep(0.2)
                if self._stop:
                    break
            time.sleep(max(0.0, 0.1 - (time.time() - began)))    # vehicle_imu_status is published at 10 Hz

    def watch(self, page):
        self.topics = list(POLL.get(page, []))

    def push(self, page, chip, qty, t, v):
        if v == v:
            self.series[(page, chip, qty)].append((t, v))

    # ---- incoming MAVLink
    def _dispatch(self, m, t):
        ty = m.get_type()
        self.count[ty] += 1
        if ty == 'SERIAL_CONTROL':
            if m.count:
                with self._rx_cv:
                    self._rx += ''.join(chr(x) for x in m.data[:m.count])
                    self._rx_cv.notify_all()
        elif ty == 'HEARTBEAT':
            if m.get_srcComponent() == 1:
                self.last_hb, self.armed = t, bool(m.base_mode & 128)
        elif ty == 'STATUSTEXT':
            text = m.text.rstrip('\x00')
            if getattr(m, 'id', 0):                         # a long text comes in 50-character chunks
                text = self._chunks.pop(m.id, '') + text
                if len(m.text.rstrip('\x00')) >= 50:
                    self._chunks[m.id] = text
                    return
            self._statustext(text, t)
        elif ty == 'PARAM_VALUE':
            with self._pv_cv:
                self._pv[m.param_id.rstrip('\x00')] = param_number(m.param_value, m.param_type)
                self._pv_cv.notify_all()
        elif ty == 'COMMAND_ACK':
            c = self.calstate
            if m.command == 241 and c and c['state'] == 'sent':
                c['t_last'] = t
                if m.result == 0:
                    c.update(state='running', msg='PX4 รับคำสั่งแล้ว')
                else:
                    c.update(state='failed', msg=ACK_TEXT.get(m.result, 'PX4 ตอบ result %d' % m.result) +
                             (': บอร์ด armed อยู่' if self.armed else ''))
        elif ty == 'ATTITUDE':
            roll, pitch, yaw = math.degrees(m.roll), math.degrees(m.pitch), math.degrees(m.yaw) % 360.0
            with self.lock:
                self.att = (t, m.roll, m.pitch, m.yaw)
                for q, v in (('roll', roll), ('pitch', pitch), ('yaw', yaw)):
                    self.push('level', 'EKF', q, t, v)
                self.push('mag', 'MAG', 'yaw_ekf', t, yaw)
                r = self.rot
                if r is not None:
                    if r['att'] is not None:
                        for i, v in enumerate((roll, pitch, yaw)):
                            r['datt'][i] += wrap180(v - r['att'][i])
                    r['att'] = (roll, pitch, yaw)
                    r['att_trace'].append((t, tuple(r['datt'])))
        elif ty == 'HIGHRES_IMU':
            r = self.rot
            if r is not None:
                with self.lock:
                    r['w'].append((m.time_usec, t, math.degrees(m.xgyro), math.degrees(m.ygyro), math.degrees(m.zgyro)))
        elif ty == 'GPS_RAW_INT':
            with self.lock:
                self.ext['gps'] = t
                self.push('gps', 'GPS', 'sats', t, float(m.satellites_visible) if m.satellites_visible != 255 else NAN)
                self.push('gps', 'GPS', 'fix', t, float(m.fix_type))
                if m.fix_type >= 2 and (m.lat or m.lon):
                    lat, lon = m.lat / 1e7, m.lon / 1e7
                    if self.gps0 is None:
                        self.gps0 = (lat, lon, False)              # until the user sets one: the first fix
                    n, e = north_east(lat, lon, self.gps0[0], self.gps0[1])
                    for q, v in (('lat', lat), ('lon', lon), ('alt', m.alt / 1e3), ('north', n), ('east', e), ('dist', math.hypot(n, e)),
                                 ('hdop', m.eph / 100.0 if m.eph != 65535 else NAN), ('speed', m.vel / 100.0 if m.vel != 65535 else NAN)):
                        self.push('gps', 'GPS', q, t, v)
        elif ty in ('SCALED_PRESSURE', 'SCALED_PRESSURE2'):
            key = self.baro_inst.get(0 if ty == 'SCALED_PRESSURE' else 1)
            if key and m.press_abs > 0:
                pa = m.press_abs * 100.0
                with self.lock:
                    self.push('baro', key, 'p', t, m.press_abs)
                    self.push('baro', key, 'temp', t, m.temperature / 100.0)
                    self.push('baro', key, 'alt', t, alt_isa(pa))
                    if key in self.tare:
                        dh = alt_isa(pa) - alt_isa(self.tare[key])
                        self.push('baro', key, 'dh', t, dh)
                        self.push('baro', key, 'dh_t', t, dh * (self.room_c + 273.15) / (288.15 - 0.0065 * alt_isa(pa)))
                    self.baro_last[key] = (t, pa)
                    a, b = self.baro_last.get('BARO1'), self.baro_last.get('BARO2')
                    if key == 'BARO1' and a and b and abs(a[0] - b[0]) < 0.5:
                        self.push('baro', 'DIFF', 'dp', t, a[1] - b[1])

    def _statustext(self, text, t):
        self.log.append(text)
        c = self.calstate
        if not c or c['state'] not in ('sent', 'running'):
            return
        kind, v = cal_event(text)
        c['t_last'] = t
        c['log'].append(text)
        page = c['page']
        if kind in ('started', 'pending', 'detected', 'measuring', 'rotate', 'side_done', 'hold', 'side_result'):
            c['last'] = kind                                # what the pictures of the window go by (cal_phase)
        if kind == 'info' and v and any(k in v for k in ('Blow into', 'Create air pressure', 'Positive pressure')):
            c['blow'] = True
        if kind == 'started':
            c.update(state='running', msg={'mag': 'จับบอร์ดในท่าใดท่าหนึ่งให้นิ่ง แล้วรอคำสั่งถัดไป',
                                           'gyro': 'วางบอร์ดนิ่ง ห้ามแตะ', 'accel': 'วางบอร์ดนิ่งทีละท่า ให้ครบ 6 ท่า',
                                           'level': 'วางบอร์ดราบบนโต๊ะที่ได้ระดับ ห้ามแตะ', 'airspeed': 'บังลมที่ pitot ไว้ แล้วรอ'}.get(page, ''))
        elif kind == 'progress':
            c['progress'] = min(v, 100)                     # accel reports 17 % per side: 102 after the sixth
        elif kind == 'pending':
            c['pending'] = v
            c['done'] = [s for s in SIDES if s not in v]
            if c.get('side') is None and v:
                c['msg'] = 'ท่าที่ยังเหลือ: %s' % ', '.join(SIDE_TH.get(s, s) for s in v)
        elif kind == 'detected':
            c['side'] = v
            c['msg'] = 'PX4 เห็นท่า: %s' % SIDE_TH.get(v, v) + (' → รอสักครู่' if page == 'accel' else '')
        elif kind == 'measuring':
            c['side'] = v
            c['msg'] = 'กำลังวัดท่า "%s" ถือ/วางให้นิ่ง' % SIDE_TH.get(v, v)
        elif kind == 'rotate':
            c['msg'] = 'ท่า "%s": หมุนบอร์ดรอบแกนตั้งช้า ๆ จนขึ้นว่าท่านี้เสร็จ' % SIDE_TH.get(c.get('side'), c.get('side') or '')
        elif kind == 'side_done':
            if v not in c['done']:
                c['done'].append(v)
            c['pending'] = [s for s in c['pending'] if s != v]
            c['side'] = None
            left = [s for s in SIDES if s not in c['done']]
            c['msg'] = 'ท่า "%s" เสร็จ' % SIDE_TH.get(v, v) + (' → ท่าถัดไป: %s' % SIDE_TH[left[0]] if left else '')
        elif kind == 'hold':
            c['msg'] = 'วางบอร์ดให้นิ่งในท่าที่ยังเหลือ'
        elif kind == 'done':
            c.update(state='done', progress=100, msg='set zero %s สำเร็จ' % PAGE_TITLE[page])
            self.cal_done.add(page)
            threading.Thread(target=self._cal_finish, args=(c,), daemon=True).start()
        elif kind == 'failed':
            why = [x for x in c['log'][-4:-1] if not x.startswith('[cal]')]
            c.update(state='failed', msg='ไม่สำเร็จ: %s' % fail_th(' / '.join(why + [v])))
        elif kind == 'cancelled':
            c.update(state='failed', msg='ยกเลิกแล้ว')
        elif kind == 'info' and v:                          # the airspeed calibration talks in plain "[cal] ..." lines
            c['msg'] = next(('%s  (%s)' % (th, v) for key, th in INFO_TH if key in v), v)
        elif kind == 'text' and v:
            c['msg'] = fail_th(v)

    # ---- uORB topics read through the shell
    def on_topic(self, topic, parsed, t):
        with self.lock:
            if topic == 'vehicle_imu_status':
                for f in parsed.values():
                    key = st.which_part('sensor_accel', st.device(f.get('accel_device_id')))
                    g, a = arr(f.get('mean_gyro')), arr(f.get('mean_accel'))
                    if not key or len(g) != 3 or len(a) != 3:
                        continue
                    gid, aid = st.num(f.get('gyro_device_id')), st.num(f.get('accel_device_id'))
                    self.seen[key], self.ids[key] = True, (gid, aid)
                    self.detail[key] = 'raw %.0f Hz, error %d' % (st.num(f.get('accel_raw_rate_hz')), st.num(f.get('accel_error_count')) +
                                                                  st.num(f.get('gyro_error_count')))
                    gc, ac = self.cal.gyro(gid, g), self.cal.accel(aid, a)
                    for i, ax in enumerate('xyz'):
                        self.push('gyro', key, 'raw_' + ax, t, math.degrees(g[i]))
                        self.push('gyro', key, ax, t, math.degrees(gc[i]))
                        self.push('accel', key, 'raw_' + ax, t, a[i])
                        self.push('accel', key, ax, t, ac[i])
                    roll, pitch = tilt(ac)
                    if key == 'IMU1' or not self.seen.get('IMU1'):
                        self.tilt_acc = (t, math.radians(roll), math.radians(pitch), key)
                    for q, v in (('norm', vnorm(ac)), ('roll', roll), ('pitch', pitch), ('temp', st.num(f.get('temperature_accel'))),
                                 ('noise', math.sqrt(max(sum(arr(f.get('var_accel')) or [NAN]), 0.0) / 3.0))):
                        self.push('accel', key, q, t, v)
                    self.push('gyro', key, 'temp', t, st.num(f.get('temperature_gyro')))
            elif topic == 'sensor_combined':
                f = parsed.get(0) or {}
                g, a = arr(f.get('gyro_rad')), arr(f.get('accelerometer_m_s2'))
                if len(g) == 3 and len(a) == 3:
                    roll, pitch = tilt(a)
                    for i, ax in enumerate('xyz'):
                        self.push('gyro', 'PX4', ax, t, math.degrees(g[i]))
                        self.push('accel', 'PX4', ax, t, a[i])
                    for q, v in (('norm', vnorm(a)), ('roll', roll), ('pitch', pitch)):
                        self.push('accel', 'PX4', q, t, v)
            elif topic in ('sensor_mag', 'vehicle_magnetometer'):
                for f in parsed.values():
                    dev = st.device(f.get('device_id'))
                    if not dev:
                        continue
                    key = st.which_part('sensor_mag', dev) or 'EXT'
                    if topic == 'sensor_mag':
                        v = [st.num(f.get(a)) for a in 'xyz']
                        self.seen[key], self.ids[key] = True, (st.num(f.get('device_id')),)
                        self.detail[key] = 'error %d' % st.num(f.get('error_count'))
                        if key == 'EXT':
                            self.ext['extmag'] = t
                        c = self.cal.mag(st.num(f.get('device_id')), v)       # the stored set zero, nothing else
                        ta = self.tilt_now(t)                  # gravity first: the EKF attitude can be off (Rev A, 2026-12-23)
                        for i, ax in enumerate('xyz'):
                            self.push('mag', key, 'raw_' + ax, t, v[i])
                            self.push('mag', key, ax, t, c[i])
                        self.push('mag', key, 'B_raw', t, vnorm(v))
                        self.push('mag', key, 'B', t, vnorm(c))
                        self.push('mag', key, 'heading', t, heading(c, ta[1] if ta else 0.0, ta[2] if ta else 0.0))
                    else:                                      # what PX4 itself uses: the same minus its own bias estimate
                        v = arr(f.get('magnetometer_ga'))
                        if len(v) != 3:
                            continue
                        ta = self.tilt_now(t)
                        self.push('mag', key, 'px4_B', t, vnorm(v))
                        self.push('mag', key, 'px4_heading', t, heading(v, ta[1] if ta else 0.0, ta[2] if ta else 0.0))
            elif topic == 'sensor_baro':
                self.baro_inst = {}
                for inst, f in parsed.items():
                    key = st.which_part('sensor_baro', st.device(f.get('device_id')))
                    if key:
                        self.baro_inst[inst] = key
                        self.seen[key], self.ids[key] = True, (st.num(f.get('device_id')),)
                        self.detail[key] = 'error %d' % st.num(f.get('error_count'))
            elif topic == 'differential_pressure':
                f = parsed.get(0) or {}
                raw = st.num(f.get('differential_pressure_pa'))
                if raw == raw:
                    self.ext['airspeed'] = t
                    self.push('airspeed', 'ASPD', 'dp_raw', t, raw)
                    self.push('airspeed', 'ASPD', 'dp', t, raw - self.params.get('SENS_DPRES_OFF', 0.0))     # as the sensors module does
                    self.push('airspeed', 'ASPD', 'temp', t, st.num(f.get('temperature')))
            elif topic == 'airspeed':
                f = parsed.get(0) or {}
                self.push('airspeed', 'ASPD', 'ias', t, st.num(f.get('indicated_airspeed_m_s')))
                self.push('airspeed', 'ASPD', 'tas', t, st.num(f.get('true_airspeed_m_s')))
            elif topic == 'distance_sensor':
                f = parsed.get(0) or {}
                d = st.num(f.get('current_distance'))
                if d == d:
                    self.ext['range'] = t
                    self.push('range', 'LIDAR', 'dist', t, d)
                    self.push('range', 'LIDAR', 'quality', t, st.num(f.get('signal_quality')))
            elif topic == 'battery_status':
                for f in parsed.values():
                    if f.get('connected') == 'True':           # without a power module PX4 publishes an empty battery
                        v, i = st.num(f.get('voltage_v')), st.num(f.get('current_a'))
                        self.ext['power'] = t
                        for q, x in (('v', v), ('i', i), ('w', v * i)):
                            self.push('power', 'PM', q, t, x)
                        break
            elif topic == 'sensor_gps':
                f = parsed.get(0) or {}
                if f:
                    self.ext['gps'] = t
                    self.push('gps', 'GPS', 'eph', t, st.num(f.get('eph')))
                    self.push('gps', 'GPS', 'epv', t, st.num(f.get('epv')))

    def tilt_now(self, t):
        """(time, roll, pitch) in radians: from gravity when an IMU was read in the last 1.5 s, else from the EKF."""
        if self.tilt_acc and t - self.tilt_acc[0] < 1.5:
            return self.tilt_acc
        return self.att if self.att and t - self.att[0] < 1.0 else None

    def scan(self):
        """Which of the five parts PX4 sees, what is plugged in, its version, and the stored calibration."""
        self.seen = {p['key']: False for p in st.PARTS}
        self.ext = {}
        self.read_params()                                  # first: the airspeed offset is used while reading
        for t in ('vehicle_imu_status', 'sensor_mag', 'sensor_baro', 'sensor_gps', 'differential_pressure', 'distance_sensor', 'battery_status'):
            self.on_topic(t, st.parse_listener(self.shell('listener ' + t, 6)), time.time())
        m = re.search(r'PX4 version: (.+)', st.clean(self.shell('ver all', 6)))
        self.version = m.group(1).strip() if m else ''
        self.cfg = {}
        for name in ENABLE_NAMES:                           # absent from a firmware built without the driver
            v = self.get_param(name, tries=2)
            if v is not None:
                self.cfg[name] = v
        self.probe()
        return self.seen

    def has(self, ext):
        """An external sensor counts as present while PX4 published it in the last 25 s (it is re-read every 8 s)."""
        return time.time() - self.ext.get(ext, 0.0) < 25.0

    def probe(self):
        """What answers on the external ports whether or not a driver runs: the I2C buses of the GPS port (1) and of
        the AIR and power ports (4), and the GPS UART. A part that answers here but is not in `ext` has no driver."""
        i2c = {}
        for bus in (1, 4):
            text = st.clean(self.shell('i2cdetect -b %d' % bus, 30))
            i2c[bus] = [int(tok, 16) for line in text.split('\n') if re.match(r'^[0-7]0:', line) for tok in line.split()[1:] if tok != '--']
        g = st.clean(self.shell('gps status', 8))
        m, r = re.search(r'status: (OK|NOT OK).*?baudrate: (\d+)', g), re.search(r'rate reading:\s+(\d+) B/s', g)
        self.i2c, self.gps_uart = i2c, ((m.group(1) == 'OK', int(m.group(2)), int(r.group(1)) if r else 0) if m else None)
        return i2c

    def driver_off(self, page):
        """True when this page's sensor needs the parameters of ENABLE to be set (and, for the power module, when a
        part of the INA226 kind is what answers on the bus)."""
        if page not in ENABLE or (page == 'power' and 0x41 not in self.i2c.get(4, ())):
            return False
        return any(self.cfg.get(n) is not None and int(self.cfg[n]) != v for n, v in ENABLE[page][0])

    def ports_report(self):
        """The ports in words, one line each: what answers, and what to do about a part PX4 does not read yet."""
        g, out = self.gps_uart, []
        out.append('GPS1 (UART): ' + ('อ่านสถานะไม่ได้' if g is None else 'PX4 คุยกับ GPS ได้ (%d baud, %d B/s)' % g[1:] if g[0] else
                                      'ไม่มีข้อมูลเข้า (0 B/s): ยังไม่ได้เสียบ GPS หรือสาย TX/RX/ไฟเลี้ยงมีปัญหา'))
        for bus, port in ((1, 'GPS1 (I2C1)'), (4, 'AIR + POWER (I2C4)')):
            found = self.i2c.get(bus, [])
            out.append('%s: %s' % (port, ',  '.join('0x%02X %s' % (a, I2C_NAME.get((bus, a), 'อุปกรณ์ที่ไม่รู้จัก')) for a in found) or 'ไม่มีอุปกรณ์ตอบ'))
        for page, ext, addrs, bus in (('airspeed', 'airspeed', (0x28,), 4), ('power', 'power', (0x41, 0x45), 4), ('mag', 'extmag', (0x0E,), 1)):
            if any(a in self.i2c.get(bus, ()) for a in addrs):
                name = 'compass ภายนอก' if ext == 'extmag' else PAGE_TITLE[page]
                out.append('→ %s: %s' % (name, 'PX4 อ่านค่าได้แล้ว' if self.has(ext) else
                                         'ตอบบนสายแต่ driver ปิดอยู่: กดปุ่ม "เปิด driver" ในหน้า %s' % PAGE_TITLE[page] if self.driver_off(page) else
                                         'ตอบบนสายแต่ PX4 ยังไม่อ่าน: reboot บอร์ด (driver เริ่มตอน boot)'))
        lidar = self.cfg.get('SENS_TFMINI_CFG')
        out.append('LIDR (UART8): ตรวจจากสายไม่ได้  driver %s%s' % ('ปิด (SENS_TFMINI_CFG = %d)' % lidar if lidar is not None and int(lidar) != 103 else 'เปิด',
                                                                 '  PX4 อ่านระยะได้แล้ว' if self.has('range') else ''))
        return out

    def set_param(self, name, value):
        """Write one INT32 parameter over MAVLink and wait for PX4 to echo it."""
        raw = struct.unpack('<f', struct.pack('<i', int(value)))[0]
        for _ in range(3):
            with self._pv_cv:
                self._pv.pop(name, None)
            with self._tx:
                self.mav.mav.param_set_send(self.tsys, 1, name.encode(), raw, 6)
            end = time.time() + 1.0
            with self._pv_cv:
                while name not in self._pv and time.time() < end:
                    self._pv_cv.wait(0.05)
                if self._pv.get(name) == float(int(value)):
                    return True
        return False

    def enable_driver(self, page):
        """Set the parameter that makes PX4 start this sensor's driver, save, reboot. The link ends with the reboot."""
        pairs, what = ENABLE[page]
        for name, value in pairs:
            if not self.set_param(name, value):
                raise LinkError('ตั้ง %s = %d ไม่สำเร็จ (firmware นี้อาจไม่มี driver ของ %s)' % (name, value, what))
        self.shell('param save', 10)
        if self.session is not None:
            self.session.log_cal('\n===== %s  %s (driver: %s), then reboot' % (
                datetime.datetime.now().isoformat(timespec='seconds'), ', '.join('%s = %d' % x for x in pairs), what))
        self._send_serial('reboot\n')                       # no answer comes back: the board restarts
        time.sleep(0.4)
        self.error = 'บอร์ดกำลัง reboot หลังเปิด driver'

    def get_param(self, name, tries=3):
        for _ in range(tries):
            with self._pv_cv:
                self._pv.pop(name, None)
            with self._tx:
                self.mav.mav.param_request_read_send(self.tsys, 1, name.encode(), -1)
            end = time.time() + 0.7
            with self._pv_cv:
                while name not in self._pv and time.time() < end:
                    self._pv_cv.wait(0.05)
                if name in self._pv:
                    return self._pv[name]
        return None

    def read_params(self):
        out, skip = {}, set()
        for name in param_names():
            if name[:-4] in skip or name[:-6] in skip:      # this slot does not exist: do not wait for its other names
                continue
            v = self.get_param(name)
            if v is None:
                if name.endswith('_ID'):
                    skip.add(name[:-2])
                continue
            out[name] = v
        if 'SENS_BOARD_X_OFF' not in out:
            raise LinkError('PX4 ไม่ตอบ parameter (SENS_BOARD_X_OFF)')
        self.params, self.cal = out, CalParams(out)
        self.params_text = '\n'.join('%-20s %s' % (k, fnum(v, 9)) for k, v in sorted(out.items()))
        return out

    def chips(self, page):
        with self.lock:
            have = {c for (pg, c, _), s in self.series.items() if pg == page and s and time.time() - s[-1][0] < 5.0}
        return [c for c in CHIPS[page] if c in have]

    def live(self, page, window=3.0):
        """{(chip, quantity): (latest, mean, sigma, n)} over the last `window` seconds."""
        now, out = time.time(), {}
        with self.lock:
            for (pg, chip, q), s in self.series.items():
                if pg != page or not s or now - s[-1][0] > 3.0:
                    continue
                vals = []
                for t, v in reversed(s):
                    if now - t > window:
                        break
                    vals.append(v)
                r = stats(vals, q in CIRCULAR)
                out[(chip, q)] = (s[-1][1], r['mean'], r['std'], r['n'])
        return out

    def collect(self, page, t0, t1):
        with self.lock:
            return {(chip, q): [(t, v) for t, v in s if t0 <= t <= t1] for (pg, chip, q), s in self.series.items() if pg == page}

    def zero_state(self, page):
        if page == 'baro':
            return 'tare' if self.tare else 'no'
        if page == 'gps':
            return 'tare' if self.gps0 and self.gps0[2] else 'first fix'
        if page in ('range', 'power'):
            return ''
        if page in self.cal_done:
            return 'this session'
        if page == 'airspeed':
            return 'stored' if abs(self.params.get('SENS_DPRES_OFF', 0.0)) > 0.0 else 'no'
        ids = [d for k in ('IMU1', 'IMU2', 'MAG') for d in self.ids.get(k, ()) if (k == 'MAG') == (page == 'mag')]
        return self.cal.zero_state(page, ids)

    # ---- set zero
    def set_tare(self, page='baro'):
        """Barometer: the pressure now becomes height zero. GPS: the mean position of the last 5 s becomes the origin."""
        now = time.time()
        with self.lock:
            if page == 'gps':
                pts = [[v for t, v in self.series.get(('gps', 'GPS', q), ()) if now - t < 5.0] for q in ('lat', 'lon')]
                if pts[0] and pts[1]:
                    self.gps0 = (sum(pts[0]) / len(pts[0]), sum(pts[1]) / len(pts[1]), True)
                return self.gps0 if self.gps0 and self.gps0[2] else None
            self.tare = {k: v[1] for k, v in self.baro_last.items() if now - v[0] < 2.0}
        return self.tare

    # ---- the 3-D picture
    def last(self, page, chip, qtys, age=2.0):
        """The newest value of each quantity of one chip, or None when one is missing or older than `age`."""
        now, out = time.time(), []
        with self.lock:
            for q in qtys:
                s = self.series.get((page, chip, q))
                if not s or now - s[-1][0] > age:
                    return None
                out.append(s[-1][1])
        return out

    def pose_now(self):
        """PX4's name for the pose the board is in now, from gravity (None between poses or without an IMU reading)."""
        acc = next((a for a in (self.last('accel', k, 'xyz') for k in ('IMU1', 'IMU2')) if a), None)
        return down_side(acc) if acc else None

    def scene(self, page):
        """What the picture of a page shows, or None: R = body-to-world matrix of the board drawn solid and where
        it comes from, ghost = a second attitude drawn as an outline, vec = one arrow in world axes (name, vector,
        length 0..1), lines = text. Compass, gyro and accel pages: the board as gravity says it lies; level page:
        the board as EKF2 says, with gravity's answer as the outline."""
        if page not in ('mag', 'gyro', 'accel', 'level'):
            return None
        now = time.time()
        key = next((k for k in ('IMU1', 'IMU2') if self.last('accel', k, 'xyz')), None)
        acc = self.last('accel', key, 'xyz') if key else None
        Ra = from_gravity(acc) if acc else None
        att = self.att if self.att and now - self.att[0] < 1.0 else None
        Re = dcm(att[1], att[2], 0.0) if att else None
        out = dict(R=Ra, src='gravity (%s)' % key if Ra else '', ghost=Re, ghost_src='EKF2' if Re else '', vec=None, lines=[])
        if acc:
            r, p = tilt(acc)
            side = down_side(acc)
            out['lines'] += ['gravity: roll %+.1f  pitch %+.1f deg' % (r, p),
                             'PX4 เรียกท่านี้ว่า: %s' % ('%s (%s)' % (SIDE_TH[side], side) if side else 'อยู่ระหว่างท่า')]
        if att:
            out['lines'].append('EKF2:    roll %+.1f  pitch %+.1f deg' % (math.degrees(att[1]), math.degrees(att[2])))
        if page == 'level':
            out.update(R=Re, src='EKF2' if Re else '', ghost=Ra, ghost_src='gravity (%s)' % key if Ra else '')
        elif page == 'gyro' and key:
            w = self.last('gyro', key, 'xyz')
            R = Ra or Re
            if w and R:
                rate = vnorm(w)
                out['vec'] = ('rate', mv(R, [c / rate for c in w]) if rate > 0.5 else [0.0, 0.0, 0.0], min(rate / 90.0, 1.0))
                out['lines'].append('rate %.2f deg/s%s' % (rate, '' if rate > 0.5 else '  (นิ่ง)'))
        elif page == 'mag':
            chip = next((c for c in ('EXT', 'MAG') if self.last('mag', c, 'xyz')), None)
            m = self.last('mag', chip, 'xyz') if chip else None
            ta = self.tilt_now(now)
            if m and ta:
                h = heading(m, ta[1], ta[2])
                R = dcm(ta[1], ta[2], math.radians(h))
                b = mv(R, m)
                out.update(R=R, src='gravity + compass (%s)' % chip, ghost=None, ghost_src='', vec=('B', [c / (vnorm(b) or 1.0) for c in b], 1.0))
                px = self.last('mag', chip, ['px4_B'])
                if not 0.25 <= vnorm(m) <= 0.65:
                    out['lines'].append('⚠ |B| %.2f G ผิดปกติ (โลกราว 0.4): มีแม่เหล็ก/เหล็กใกล้ หรือ set zero ยังไม่ดี' % vnorm(m))
                elif px and abs(px[0] - vnorm(m)) > 0.15 * vnorm(m):
                    out['lines'].append('⚠ PX4 หัก bias ที่ประมาณเองอยู่: มันใช้ |B| %.2f G แทน %.2f G' % (px[0], vnorm(m)))
                out['lines'].append('หัวบอร์ดชี้ทิศ: %s (%.0f deg จากเหนือแม่เหล็ก)' % (COMPASS_TH[int((h + 22.5) // 45) % 8], h))
                out['lines'].append('|B| %.3f G   dip %+.1f deg   ภาพนี้อ้างทิศเหนือจริง ไม่ใช่ทิศของโต๊ะ' % (
                    vnorm(m), math.degrees(math.atan2(b[2], math.hypot(b[0], b[1])))))
        return out if out['R'] or out['ghost'] else None

    def start_cal(self, page):
        self.calstate = dict(page=page, state='prepare', progress=0, done=[], pending=[], side=None, log=[], tries=0,
                             msg='กำลังสำรองค่า calibration เดิม', t0=time.time(), t_last=time.time())
        threading.Thread(target=self._cal_begin, args=(self.calstate,), daemon=True).start()
        return self.calstate

    def _cal_begin(self, c):
        try:
            if self.session is not None and self.session.backup is None:
                self.read_params()
                shown = st.clean(self.shell('param show -a CAL_*', 20) + self.shell('param show -a SENS_BOARD_*', 10))
                self.session.backup_params(self.params_text + '\n\n# the same, as `param show` prints it (4 decimals), with every CAL_* name\n' + shown)
        except LinkError as e:
            c.update(state='failed', msg='สำรองค่าเดิมไม่สำเร็จ จึงยังไม่ส่งคำสั่ง: %s' % e)
            return
        c.update(state='sent', tries=1, t0=time.time(), t_last=time.time(), msg='ส่งคำสั่งแล้ว รอ PX4 ตอบ')
        self._send_cal(c)

    def _send_cal(self, c):
        idx, val = CAL[c['page']]
        self.command(self.ml.MAV_CMD_PREFLIGHT_CALIBRATION, [val if i == idx - 1 else 0 for i in range(7)], c['tries'] - 1)

    def cancel_cal(self):
        self.command(self.ml.MAV_CMD_PREFLIGHT_CALIBRATION, [0] * 7)

    def _cal_watch(self, now):
        c = self.calstate
        if not c:
            return
        if c['state'] == 'sent' and now - c['t0'] > 2.0 * c['tries']:
            if c['tries'] < 3:
                c['tries'] += 1
                self._send_cal(c)
            else:
                c.update(state='failed', msg='PX4 ไม่ตอบคำสั่ง calibration')
        elif c['state'] == 'running' and now - c['t_last'] > 120.0:
            c.update(state='failed', msg='PX4 เงียบเกิน 120 วินาที ระหว่าง calibrate')

    def _cal_finish(self, c):
        old = dict(self.params)
        try:
            new = self.read_params()
        except LinkError as e:
            c['msg'] += ' (อ่านค่าใหม่ไม่ได้: %s)' % e
            return
        diff = ['%s: %s -> %s' % (k, fnum(old.get(k), 7) or '-', fnum(v, 7)) for k, v in sorted(new.items()) if old.get(k) != v]
        c['changed'] = diff
        if self.session is not None:
            self.session.log_cal('\n===== %s  set zero %s\n%s\n-- parameters changed (%d)\n%s' % (
                datetime.datetime.now().isoformat(timespec='seconds'), c['page'], '\n'.join(c['log']), len(diff), '\n'.join(diff)))

    def wait_cal(self, echo=None, timeout=900):
        """Block until the running calibration ends (command-line use). Returns True on success."""
        c, shown, end = self.calstate, None, time.time() + timeout
        while c['state'] in ('prepare', 'sent', 'running') and time.time() < end and self.alive():
            if echo and (c['msg'], c['progress']) != shown:
                shown = (c['msg'], c['progress'])
                echo('%3d%%  %s' % shown[::-1])
            time.sleep(0.1)
        if echo:
            echo('%s: %s' % (c['state'], c['msg']))
        t = time.time()
        while c['state'] == 'done' and 'changed' not in c and time.time() - t < 30:
            time.sleep(0.1)
        return c['state'] == 'done'

    # ---- tests
    def turn_start(self):
        with self.lock:
            self.rot = dict(t0=time.time(), w=[], att=None, datt=[0.0, 0.0, 0.0], att_trace=[])
        self.set_rate('HIGHRES_IMU', 200)

    def turn_stop(self):
        """-> (data for Session.save_test with final=True, duration in s, True when the start was at rest).
        The gyro of HIGHRES_IMU is integrated on the board's own time stamps. What it reads while the board
        still lies at rest (the first STILL_S seconds) is subtracted first: on Rev A the at-rest reading was
        0.18 deg/s (2026-12-23), which is 1 degree in a 5 s test. If the board already moved in that time,
        nothing is subtracted and the caller is told."""
        with self.lock:
            r, self.rot = self.rot, None
        self.set_rate('HIGHRES_IMU', 50)
        w, data = r['w'], {}
        head = [x for x in w if (x[0] - w[0][0]) / 1e6 <= STILL_S] if w else []
        rest = [stats([x[2 + i] for x in head]) for i in range(3)]
        still = len(head) >= 20 and all(s['std'] < STILL_LIMIT for s in rest)
        base = [s['mean'] if still else 0.0 for s in rest]
        ang, trace = [0.0, 0.0, 0.0], []
        for a, b in zip(w, w[1:]):
            dt = (b[0] - a[0]) / 1e6
            if 0.0 < dt < 0.25:
                for i in range(3):
                    ang[i] += (b[2 + i] - base[i]) * dt
            trace.append((b[1], tuple(ang)))
        for i, ax in enumerate('xyz'):
            data[('PX4', 'angle_' + ax)] = [(t, v[i]) for t, v in trace]
            if still:
                data[('PX4', 'still_' + ax)] = [(w[0][1], base[i])]
        for i, name in enumerate(('d_roll', 'd_pitch', 'd_yaw')):
            data[('EKF', name)] = [(t, v[i]) for t, v in r['att_trace']]
        return data, time.time() - r['t0'], still

    def record(self, page, secs):
        """Block for `secs`, then return what the page measured in that time (command-line use)."""
        self.watch(page)
        t0 = time.time()
        while time.time() - t0 < secs and self.alive():
            time.sleep(0.05)
        return self.collect(page, t0, time.time())


# ---------------------------------------------------------------- self-test and command line
def selftest():
    import tempfile
    ok = True

    def check(name, good, shown=''):
        nonlocal ok
        ok &= bool(good)
        print('%-4s %s%s' % ('ok' if good else 'BAD', name, ('  -> ' + str(shown)) if shown != '' else ''))

    ev = [cal_event(x) for x in ('[cal] calibration started: 2 gyro', '[cal] progress <35>', '[cal] back orientation detected',
                                 '[cal] back side done, rotate to a different side', '[cal] pending: front left up',
                                 '[cal] calibration done: accel', '[cal] calibration failed: timeout: no motion',
                                 '[cal] calibration cancelled', '[cal] Hold still, measuring down side', '[cal] Rotate vehicle',
                                 'motion, retrying..')]
    want = [('started', 'gyro'), ('progress', 35), ('detected', 'back'), ('side_done', 'back'), ('pending', ['front', 'left', 'up']),
            ('done', 'accel'), ('failed', 'timeout: no motion'), ('cancelled', None), ('measuring', 'down'), ('rotate', None),
            ('text', 'motion, retrying..')]
    check('calibration messages of PX4 are recognised', ev == want, '' if ev == want else ev)
    bits = struct.unpack('<f', struct.pack('<i', 2621450))[0]
    check('an INT32 parameter is read from its bits, a float as it is', param_number(bits, 6) == 2621450.0 and param_number(0.25, 9) == 0.25)
    check('parameter names cover 4 slots of gyro, accel and compass', len(param_names()) == 5 + 4 * (4 + 7 + 10) and 'CAL_ACC3_ZSCALE' in param_names())
    p = {'CAL_GYRO0_ID': 2621450.0, 'CAL_GYRO0_XOFF': 0.0052}
    check('listener array', arr('[0.00520, -0.00350, 0.00210]') == [0.0052, -0.0035, 0.0021])
    c = CalParams(dict(p, CAL_GYRO0_YOFF=-0.0035, CAL_GYRO0_ZOFF=0.0021, SENS_BOARD_X_OFF=0.0))
    g = c.gyro(2621450, [0.0052, -0.0035, 0.0021])
    check('gyro offset removed for the matching device id', max(abs(x) for x in g) < 1e-12 and c.gyro(77, [1, 2, 3]) == [1, 2, 3])
    c = CalParams({'CAL_ACC0_ID': 5, 'CAL_ACC0_XOFF': 0.05, 'CAL_ACC0_YOFF': -0.03, 'CAL_ACC0_ZOFF': 0.0, 'CAL_ACC0_ZSCALE': G / 9.79})
    a = c.accel(5, [0.05, -0.03, -9.79])
    check('accel offset and scale', abs(a[0]) < 1e-9 and abs(a[1]) < 1e-9 and abs(a[2] + G) < 1e-9, a)
    # level adjustment: PX4 publishes R * raw; a sensor rolled +2 deg reads level once X_OFF = 2
    R = dcm(math.radians(2.0), 0.0, 0.0)
    raw = tv(R, [0.0, 0.0, -G])
    c = CalParams({'SENS_BOARD_X_OFF': 2.0})
    r0, _ = tilt(raw)
    r1, p1 = tilt(c.accel(0, mv(c.R, raw)))
    check('tilt: +2 deg roll is read as +2, and as 0 with SENS_BOARD_X_OFF = 2', abs(r0 - 2.0) < 1e-6 and abs(r1) < 1e-6 and abs(p1) < 1e-6, (r0, r1))
    check('tilt: nose up 30 deg', abs(tilt([G * 0.5, 0.0, -G * math.cos(math.radians(30))])[1] - 30.0) < 1e-6)
    f_ned = [0.40, 0.0, 0.07]                                             # field: north and a little down
    body = tv(dcm(math.radians(10), math.radians(-5), math.radians(75)), f_ned)
    h = heading(body, math.radians(10), math.radians(-5))
    check('heading: 75 deg with the board tilted', abs(h - 75.0) < 1e-6, h)
    z = CalParams({'CAL_ACC0_ID': 5, 'CAL_ACC0_XOFF': 0.04, 'CAL_GYRO1_ID': 5, 'CAL_GYRO1_ZOFF': -0.01, 'CAL_MAG0_ID': 9, 'CAL_MAG2_ID': 7,
                   'CAL_MAG2_YOFF': 0.1, 'CAL_MAG2_YSCALE': 1.03})
    got = [z.zero_state('accel', [5]), z.zero_state('gyro', [5]), z.zero_state('mag', [9]), z.zero_state('mag', [7]), z.zero_state('level', [])]
    check('set zero state: an ID alone is nothing, offsets with scale 1 are PX4\'s own estimate',
          got == ['offset only', 'stored', 'no', 'stored', 'no'], got)
    n, e = north_east(13.7501, 100.5002, 13.75, 100.50)
    check('GPS: 0.0001 deg north and 0.0002 deg east at Bangkok are 11.06 m and 21.63 m', abs(n - 11.06) < 0.02 and abs(e - 21.63) < 0.03, (n, e))
    R = from_gravity([0.0, 0.0, -G])
    good = R == [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    tilted = tv(dcm(math.radians(20), math.radians(-35), 0.0), [0.0, 0.0, -G])      # what a board at roll 20, pitch -35 reads
    R = from_gravity(tilted)
    good &= all(abs(a - b) < 1e-9 for ra, rb in zip(R, dcm(math.radians(20), math.radians(-35), 0.0)) for a, b in zip(ra, rb))
    check('picture: the attitude rebuilt from gravity is the attitude (yaw 0)', good, R)
    poses = [down_side(v) for v in ([0, 0, -G], [0, 0, G], [-G, 0, 0], [G, 0, 0], [0, G, 0], [0, -G, 0], [5, 5, -5])]
    check('picture: the six poses carry PX4\'s names', poses == ['down', 'up', 'front', 'back', 'left', 'right', None], poses)
    R = from_gravity([-G, 0.0, 0.0])
    check('picture: nose down is drawn nose down', R is not None and abs(mv(R, [1.0, 0.0, 0.0])[2] - 1.0) < 1e-9)
    ev = [cal_event(x) for x in ('[cal] calibration started: 2 airspeed', '[cal] Ensure sensor is not measuring wind',
                                 '[cal] Positive pressure: OK (63 Pa)', '[cal] calibration done: airspeed')]
    check('airspeed calibration messages', [k for k, _ in ev] == ['started', 'info', 'info', 'done'] and ev[1][1].startswith('Ensure'), ev)
    ph = lambda **kw: cal_phase(dict(dict(state='running', page='accel'), **kw))
    got = [ph(state='sent'), ph(last='pending'), ph(last='detected'), ph(page='mag', last='rotate'), ph(last='side_done'), ph(page='gyro'),
           ph(page='airspeed'), ph(page='airspeed', blow=True), ph(state='done'), ph(state='failed')]
    check('calibration step for the pictures', got == ['wait', 'pose', 'still', 'rotate', 'pose', 'still', 'cover', 'blow', 'done', 'fail'], got)
    import random
    rnd, field, prs = random.Random(3), [0.40, 0.0, 0.10], []
    for _ in range(60):                                   # a compass mounted so that it needs ROTATION_YAW_270
        Rb = dcm(rnd.uniform(-1.2, 1.2), rnd.uniform(-1.2, 1.2), rnd.uniform(0, 6.28))
        mb = tv(Rb, field)
        prs.append((tv(Rb, [0.0, 0.0, -G]), (-mb[1], mb[0], mb[2])))      # what turns back into mb with (y, -x, z)
    ranked, spread = mag_rotation(prs)
    check('compass rotation is found from gravity alone (48 axis maps)', len(axis_maps()) == 48 and ranked[0][1] == 6 and ranked[0][0] < 1e-9
          and ranked[1][0] > 0.05 and spread > 0.3,
          [(round(s, 3), n) for s, _, n, _ in ranked[:3]])
    cm = CalParams({'CAL_MAG0_ID': 9, 'CAL_MAG0_XOFF': 0.1, 'CAL_MAG0_YOFF': -0.2, 'CAL_MAG0_YSCALE': 2.0, 'CAL_MAG0_XODIAG': 0.5})
    got = cm.mag(9, [0.3, 0.0, 0.4])                      # (0.2, 0.2, 0.4) through [[1, .5, 0], [.5, 2, 0], [0, 0, 1]]
    check('compass: offset, scale and off-diagonal terms as PX4 applies them', all(abs(a - b) < 1e-9 for a, b in zip(got, [0.3, 0.5, 0.4]))
          and cm.mag(1, [1.0, 2.0, 3.0]) == [1.0, 2.0, 3.0], got)
    check('ISA altitude: 1 hPa near sea level is about 8.3 m', abs((alt_isa(101225.0) - alt_isa(101325.0)) - 8.32) < 0.05,
          alt_isa(101225.0) - alt_isa(101325.0))
    s = stats([1.0, 2.0, 3.0, 4.0])
    check('statistics', s['n'] == 4 and s['mean'] == 2.5 and abs(s['std'] - 1.2909944) < 1e-6 and (s['min'], s['max']) == (1.0, 4.0))
    s = stats([359.0, 1.0, 0.0, 358.0, 2.0], True)
    check('statistics of headings across north', abs(wrap180(s['mean'])) < 1e-6 and abs(s['std'] - 1.5811388) < 1e-6, s)
    with tempfile.TemporaryDirectory() as d:
        se = Session(d)
        data = {('IMU1', 'roll'): [(100.0 + 0.2 * i, 30.0 + 0.01 * (i % 3 - 1)) for i in range(30)],
                ('IMU2', 'roll'): [(100.1 + 0.2 * i, 30.4) for i in range(30)], ('IMU1', 'norm'): [(100.0, 9.80), (101.0, 9.82)]}
        rows, png = se.save_test('accel', data, 6.0, 'roll', 30.0, 'ลิ่ม 30 องศา', 'stored')
        r = [x for x in rows if x['chip'] == 'IMU2' and x['quantity'] == 'roll'][0]
        good = len(rows) == 3 and r['mean'] == '30.4000' and r['error'] == '0.4000' and r['error_pct'] == '1.333' and r['n'] == '30'
        text = open(se.csv, encoding='utf-8-sig').read()
        good &= text.startswith('time,test_no,sensor') and 'ลิ่ม 30 องศา' in text and open(se.csv, 'rb').read(3) == b'\xef\xbb\xbf'
        check('a test becomes rows in results.csv (UTF-8 with BOM, Thai text kept)', good, '' if good else rows)
        if png:
            check('and a PNG figure', os.path.getsize(png) > 5000, os.path.basename(png))
        else:
            print('skip the PNG check: matplotlib is not installed')
        rows, _ = se.save_test('gyro', {('PX4', 'angle_z'): [(1.0, 0.0), (2.0, 45.0), (3.0, 90.6)]}, 2.0, 'angle_z', 90.0, final=True)
        check('an accumulated angle is reported by its last value', rows[0]['mean'] == '90.6000' and rows[0]['error'] == '0.6000' and rows[0]['std'] == '', rows[0])
        se2 = Session(d)
        check('a new session continues the numbering', se2.no == 2 and len(se2.rows) == 4, (se2.no, len(se2.rows)))
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def opt(name, default=None):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv and len(sys.argv) > sys.argv.index(name) + 1 else default


def show_rows(rows, only=None):
    print('%-6s %-9s %-7s %12s %10s %6s %7s %10s %10s' % ('chip', 'quantity', 'unit', 'mean', 'sigma', 'n', 'Hz', 'reference', 'error'))
    for r in rows:
        if only is None or r['quantity'] in only or r['reference']:
            print('%-6s %-9s %-7s %12s %10s %6s %7s %10s %10s' % (r['chip'], r['quantity'], r['unit'], r['mean'], r['std'], r['n'],
                                                                  r['rate_hz'], r['reference'], r['error']))


def main():
    try:
        sys.stdout.reconfigure(errors='replace')
    except AttributeError:
        pass
    if '--selftest' in sys.argv:
        raise SystemExit(selftest())
    if '--plot' in sys.argv:                                # internal: one figure from a JSON file (see plot_file)
        with open(sys.argv[sys.argv.index('--plot') + 1], encoding='utf-8') as f:
            raise SystemExit(0 if plot_png(**json.load(f)) else 1)
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    for o in ('--out', '--secs', '--qty', '--ref', '--cond'):
        if opt(o) in args:
            args.remove(opt(o))
    need = {'cal': CAL, 'test': PAGES, 'enable': ENABLE}
    if not args or args[0] not in ('status', 'ports', 'cal', 'test', 'turn', 'enable', 'magrot') or (args[0] in need and (len(args) < 2 or args[1] not in need[args[0]])):
        print(__doc__)
        raise SystemExit(2)
    session = Session(opt('--out', '.')) if args[0] not in ('status', 'ports', 'magrot') else None
    for attempt in range(3):                                # opening can fail once when the board is being handled
        link = Link(session=session)
        try:
            link.open()
            break
        except LinkError as e:
            if attempt == 2:
                raise SystemExit(str(e))
            time.sleep(2.0)
    code = 0
    try:
        ref = float(opt('--ref')) if opt('--ref') is not None else None
        if args[0] == 'status':
            print('port %s   PX4 %s' % (link.port, link.version))
            for p in st.PARTS:
                print('  %-5s %s %-9s %-9s  %s  %s' % (p['key'], p['ref'], p['chip'], p['where'], 'seen' if link.seen.get(p['key']) else 'NOT SEEN',
                                                       link.detail.get(p['key'], '')))
            print('external: ' + '  '.join('%s=%s' % (EXT_NAME[k], 'seen' if link.has(k) else 'no') for k in EXT_NAME) +
                  '   drivers: ' + '  '.join('%s=%s' % (n, fnum(link.cfg.get(n)) or '?') for n in ENABLE_NAMES))
            print('set zero stored: ' + '  '.join('%s=%s' % (pg, link.zero_state(pg)) for pg in CAL))
            print(link.params_text)
        elif args[0] == 'cal':
            link.start_cal(args[1])
            good = link.wait_cal(echo=lambda s: print(s, flush=True))
            for line in link.calstate.get('changed', []):
                print('  ' + line)
            if session.backup:
                print('old values saved: %s' % session.backup)
            code = 0 if good else 1
        elif args[0] == 'ports':
            print('\n'.join(link.ports_report()))
        elif args[0] == 'magrot':
            limit = float(opt('--secs', '180'))
            print('put the board in several steep poses, a few seconds each (nose down, nose up, right edge down, left edge down); '
                  'this stops by itself when the answer is firm, at most %d s' % limit, flush=True)
            link.watch('mag')
            t0, said, ranked, firm, cov = time.time(), 0.0, None, False, [0.0, 0.0]
            while time.time() - t0 < limit and link.alive() and not firm:
                time.sleep(2.0)
                now = time.time()
                mag, acc = link.collect('mag', t0, now), link.collect('accel', t0, now)
                chip = next((c for c in ('EXT', 'MAG') if mag.get((c, 'x'))), None)
                imu = next((k for k in ('IMU1', 'IMU2') if acc.get((k, 'x'))), None)
                pairs = []
                if chip and imu:
                    av = list(zip(*[acc[(imu, q)] for q in 'xyz']))
                    for (t, mx), (_, my), (_, mz) in zip(*[mag[(chip, q)] for q in 'xyz']):
                        near = min(av, key=lambda s: abs(s[0][0] - t))
                        a = [s[1] for s in near]
                        if abs(near[0][0] - t) < 0.2 and abs(vnorm(a) - G) < 0.4:      # the board nearly at rest: gravity only
                            pairs.append((a, (mx, my, mz)))
                if len(pairs) < 30:
                    continue
                ranked, _ = mag_rotation(pairs)
                cov = [stats([a[i] / vnorm(a) for a, _ in pairs])['std'] for i in (0, 1)]
                firm = min(cov) > 0.30 and ranked[0][0] < 0.5 * ranked[1][0] and now - t0 > 12
                if now - said > 10 or firm:
                    said = now
                    print('%3.0f s  %d samples  tilt nose %.2f  left/right %.2f (need 0.30 each)  best %s spread %.3f, next %s %.3f' % (
                        now - t0, len(pairs), cov[0], cov[1], ranked[0][2], ranked[0][0], ranked[1][2], ranked[1][0]), flush=True)
            if not ranked:
                print('not enough compass and accelerometer samples')
                code = 1
            else:
                for sp, rid, name, mean in ranked[:6] + [r for r in ranked[6:] if r[1] == 0]:
                    print('  %-34s %-8s field along "up": mean %+.3f G, spread %.3f G' % (name, '' if rid is None else '(-R %d)' % rid, mean, sp))
                print('%s: %s%s' % ('RESULT' if firm else 'NOT FIRM, best so far', ranked[0][2], '' if ranked[0][1] is None else ' (-R %d)' % ranked[0][1]))
                code = 0 if firm else 1
        elif args[0] == 'enable':
            link.enable_driver(args[1])
            print('%s saved, board rebooting: wait 15 s, then run `status`' % ', '.join('%s = %d' % x for x in ENABLE[args[1]][0]))
        elif args[0] == 'test':
            page, secs = args[1], float(opt('--secs', '10'))
            if page == 'baro':
                link.watch('baro')
                time.sleep(1.0)
                link.set_tare()
            data = link.record(page, secs)
            rows, png = session.save_test(page, data, secs, opt('--qty'), ref, opt('--cond', ''), link.zero_state(page))
            show_rows(rows)
            print('saved: %s%s' % (session.csv, ('  ' + png) if png else ''))
            code = 0 if rows else 1
        else:
            secs = float(opt('--secs', '8'))
            link.turn_start()
            print('keep the board at rest for 2 s, then turn it about one axis and put it down (%d s in all)' % secs, flush=True)
            time.sleep(secs)
            data, took, still = link.turn_stop()
            if not still:
                print('the board was not at rest in the first %.1f s: the at-rest gyro reading was NOT subtracted' % STILL_S)
            rows, png = session.save_test('gyro', data, took, opt('--qty'), ref, opt('--cond', ''), link.zero_state('gyro'), final=True)
            show_rows(rows)
            print('saved: %s%s' % (session.csv, ('  ' + png) if png else ''))
            code = 0 if rows else 1
    except LinkError as e:
        print(str(e))
        code = 1
    finally:
        link.close()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
