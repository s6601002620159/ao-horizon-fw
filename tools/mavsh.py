#!/usr/bin/env python3
"""Run NSH commands over MAVLink (SERIAL_CONTROL) on the AO-Horizon USB port, non-interactively.

Use it when PX4 has already started MAVLink on USB (the port then streams binary MAVLink and the
three-Enter nshterm trick in tools/nsh.py no longer works). Read-only unless you pass a command
that writes.

  tools/mavsh.py                       run the bring-up checks (same list as tools/nsh.py)
  tools/mavsh.py "ver all" "dmesg"     run these commands
  PORT=/dev/ttyACM0 tools/mavsh.py ... other port (default: the AO-Horizon by-id link)

Uses MavlinkSerialPort from the PX4 tree's Tools/mavlink_shell.py (PX4_TREE, default ~/px4_y4).
Output is also appended to logs/mavsh_<date>.log in the repo.
"""
import os, sys, time, glob, datetime, importlib.util

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PX4 = os.environ.get('PX4_TREE', os.path.expanduser('~/px4_y4'))
sys.path.insert(0, os.path.join(REPO, 'tools'))
from nsh import BRINGUP  # noqa: E402  (same command list as the UART/USB-nshterm helper)

spec = importlib.util.spec_from_file_location('mavlink_shell', os.path.join(PX4, 'Tools', 'mavlink_shell.py'))
ms = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ms)


def main():
    cmds = sys.argv[1:] or BRINGUP
    if cmds[:1] in (['-h'], ['--help']):
        print(__doc__)
        return
    port = os.environ.get('PORT') or (glob.glob('/dev/serial/by-id/usb-KMUTNB_PX4_AO-Horizon*') or ['/dev/ttyACM0'])[0]
    print('== MAVLink shell on %s' % port, flush=True)
    sp = ms.MavlinkSerialPort(port, 57600, devnum=10)
    os.makedirs(os.path.join(REPO, 'logs'), exist_ok=True)
    log = open(os.path.join(REPO, 'logs', 'mavsh_%s.log' % datetime.date.today().isoformat()), 'a')
    log.write('\n===== %s %s\n' % (datetime.datetime.now().isoformat(timespec='seconds'), port))
    last_hb = 0.0

    def until_prompt(timeout):
        nonlocal last_hb
        out, t0 = '', time.time()
        while time.time() - t0 < timeout:
            if time.time() - last_hb > 1.0:
                sp.mav.mav.heartbeat_send(ms.mavutil.mavlink.MAV_TYPE_GCS, ms.mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = time.time()
            d = sp.read(4096)
            if d:
                out += d
                if out.rstrip().endswith('nsh>'):
                    break
        return out

    sp.write('\n')
    until_prompt(3)
    try:
        for cmd in cmds:
            sp.write(cmd + '\n')
            out = until_prompt(20 if cmd.startswith(('i2cdetect', 'dmesg', 'sensors')) else 10)
            block = '\n$ %s\n%s' % (cmd, out.replace('\r', ''))
            print(block, flush=True)
            log.write(block)
    finally:
        sp.close()
        log.close()


if __name__ == '__main__':
    main()
