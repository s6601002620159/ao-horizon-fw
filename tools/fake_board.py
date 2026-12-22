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

Answers: listener, uorb top, <driver> status/stop, commander check, dmesg, echo, sleep, ver all,
reboot, and gpio read/write with every pin floating (no chip answers a bit-banged probe).
"""
import os, select, socket, sys, time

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


class Board:
    def __init__(self, link, scenario):
        self.link, self.scenario = link, scenario
        self.px4 = sensor_test._fake(SCENARIOS[scenario])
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
                if m.get_type() != 'SERIAL_CONTROL' or m.device != 10 or m.count == 0:
                    continue
                if not self.greeted:
                    self.say(BANNER)
                    self.greeted = True
                self.inbuf += ''.join(chr(x) for x in m.data[:m.count])
                while '\n' in self.inbuf:
                    cmd, self.inbuf = self.inbuf.split('\n', 1)
                    self.line(cmd.strip())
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
