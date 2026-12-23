#!/usr/bin/env python3
"""Run NSH commands over MAVLink (SERIAL_CONTROL) on the AO-Horizon USB port, non-interactively.

Use it when PX4 has already started MAVLink on USB (the port then streams binary MAVLink and the
three-Enter nshterm trick in tools/nsh.py no longer works). Read-only unless you pass a command
that writes.

  tools/mavsh.py                       run the bring-up checks (same list as tools/nsh.py)
  tools/mavsh.py "ver all" "dmesg"     run these commands
  PORT=/dev/ttyACM0 tools/mavsh.py ... other port (default: found by USB id 3185:0038; COMx on Windows)

Needs only Python 3 with pymavlink and pyserial (python -m pip install pymavlink pyserial); no PX4
tree. Run on the real board from Linux; Windows is covered by the self-test workflow only. Output is also appended to logs/mavsh_<date>.log in the repo.
"""
import os, sys, time, glob, datetime

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, 'tools'))
from nsh import BRINGUP  # noqa: E402  (same command list as the UART/USB-nshterm helper)
from pymavlink import mavutil  # noqa: E402

USB_ID = (0x3185, 0x0038)          # AO-Horizon running PX4 (the bootloader has another product id)


def find_port():
    """Serial port of the AO-Horizon running PX4, or None."""
    if os.environ.get('PORT'):
        return os.environ['PORT']
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if (p.vid, p.pid) == USB_ID:
                return p.device
    except Exception:
        pass
    hits = glob.glob('/dev/serial/by-id/usb-KMUTNB_PX4_AO-Horizon*')
    return hits[0] if hits else None


class Shell:
    """NSH through MAVLink SERIAL_CONTROL (device 10 = shell): the protocol PX4's own
    Tools/mavlink_shell.py uses, written here so that the tools run without a PX4 tree."""
    DEV_SHELL = 10

    def __init__(self, port, baud=57600):
        try:
            self.mav = mavutil.mavlink_connection(port, autoreconnect=True, baud=baud)
        except Exception as e:
            raise SystemExit('Cannot open %s (%s).\nClose QGroundControl and any other serial program, then try again.' % (port, e))
        self.mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        if self._heartbeat(15) is None:
            self._release()
            raise SystemExit('The board on %s does not answer (no MAVLink heartbeat in 15 s).\n'
                             'Unplug USB, plug it in again, wait 15 s and run the test again.' % port)
        self.buf = ''

    def write(self, text):
        while text:
            chunk, text = text[:70], text[70:]
            data = [ord(c) for c in chunk] + [0] * (70 - len(chunk))
            self.mav.mav.serial_control_send(
                self.DEV_SHELL, mavutil.mavlink.SERIAL_CONTROL_FLAG_EXCLUSIVE | mavutil.mavlink.SERIAL_CONTROL_FLAG_RESPOND,
                0, 0, len(chunk), data)

    def _heartbeat(self, timeout):
        """wait_heartbeat that survives pymavlink's own TypeError on messages that carry an instance id
        (BATTERY_STATUS, DISTANCE_SENSOR: seen on Rev A once a power module and a lidar were streaming)."""
        end = time.time() + timeout
        while time.time() < end:
            try:
                m = self.mav.wait_heartbeat(timeout=max(0.2, end - time.time()))
                return m
            except TypeError:
                continue
        return None

    def read(self, n):
        if not self.buf:
            try:
                m = self.mav.recv_match(condition='SERIAL_CONTROL.count!=0', type='SERIAL_CONTROL', blocking=True, timeout=0.03)
            except TypeError:                               # the same pymavlink fault: that message is lost, the shell is not
                m = None
            if m is not None:
                self.buf += ''.join(chr(x) for x in m.data[:m.count])
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def close(self):
        """End the shell session AND release the port. Windows opens a COM port exclusively, and
        pymavlink keeps the last connection alive in a global, so without this the next run() in
        the same process (--watch, --diagnose) could not open the port again."""
        try:
            self.mav.mav.serial_control_send(self.DEV_SHELL, 0, 0, 0, 0, [0] * 70)
        except Exception:
            pass
        self._release()

    def _release(self):
        try:
            self.mav.close()
        except Exception:
            pass


def run(cmds, port=None, echo=True):
    """Run NSH commands over the MAVLink shell; return [(cmd, output)]."""
    port = port or find_port() or '/dev/ttyACM0'
    if echo:
        print('== MAVLink shell on %s' % port, flush=True)
    sp = Shell(port)
    os.makedirs(os.path.join(REPO, 'logs'), exist_ok=True)
    log = open(os.path.join(REPO, 'logs', 'mavsh_%s.log' % datetime.date.today().isoformat()), 'a', encoding='utf-8', errors='replace')
    log.write('\n===== %s %s\n' % (datetime.datetime.now().isoformat(timespec='seconds'), port))
    last_hb = 0.0
    results = []

    def until_prompt(timeout, echo_of=None):
        """Read until a prompt that comes AFTER the echo of our command (stale prompts from an
        earlier session would otherwise end the wait early and shift every result by one)."""
        nonlocal last_hb
        out, t0 = '', time.time()
        while time.time() - t0 < timeout:
            if time.time() - last_hb > 1.0:
                sp.mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = time.time()
            d = sp.read(4096)
            if d:
                out += d
                clean = out.replace('\x1b[K', '').replace('\r', '')
                tail = clean.split(echo_of, 1)[1] if echo_of and echo_of in clean else ('' if echo_of else clean)
                if tail.rstrip().endswith('nsh>'):
                    break
        return out

    sp.write('\n')
    until_prompt(2)            # drain whatever an earlier session left behind
    sp.write('echo mavsh-sync\n')
    until_prompt(5, 'echo mavsh-sync')
    try:
        for cmd in cmds:
            sp.write(cmd + '\n')
            out = until_prompt(20 if cmd.startswith(('i2cdetect', 'dmesg', 'sensors')) else 10, cmd)
            out = out.replace('\r', '').replace('\x1b[K', '')
            results.append((cmd, out))
            block = '\n$ %s\n%s' % (cmd, out)
            if echo:
                print(block, flush=True)
            log.write(block)
    finally:
        sp.close()
        log.close()
    return results


def main():
    try:
        sys.stdout.reconfigure(errors='replace')      # never die on a console that lacks a character
    except AttributeError:
        pass
    cmds = sys.argv[1:] or BRINGUP
    if cmds[:1] in (['-h'], ['--help']):
        print(__doc__)
        return
    run(cmds)


if __name__ == '__main__':
    main()
