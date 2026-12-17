#!/usr/bin/env python3
"""PX4 NSH console for AO-Horizon, through either port:

  CN602 debug UART (USART3, 57600 8N1, 3.3 V USB-UART adapter)  -> /dev/ttyUSB0
  USB-C (CDC ACM; three Enters start nshterm, QGC must be closed) -> /dev/ttyACM0

  tools/nsh.py PORT                          run the bring-up checks below and exit
  tools/nsh.py PORT "ver all" "dmesg"        run these commands and exit
  tools/nsh.py PORT --boot [SECONDS]         print the boot log (start it, then press RESET); UART only
  tools/nsh.py PORT -i                       interactive terminal (picocom; Ctrl-A Ctrl-X quits)

Output is also appended to logs/nsh_<date>.log in the repo.
"""
import os, sys, time, datetime, shutil
import serial

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRINGUP = [
    'ver all', 'free', 'dmesg',
    'listener sensor_accel -n 1', 'listener sensor_gyro -n 1',
    'listener sensor_baro -n 1', 'listener sensor_mag -n 1',
    'sensors status', 'i2cdetect -b 2', 'i2cdetect -b 4',
    'px4io status', 'ls /fs/microsd', 'param show SYS_AUTOSTART',
]


def log_open():
    os.makedirs(os.path.join(REPO, 'logs'), exist_ok=True)
    return open(os.path.join(REPO, 'logs', 'nsh_%s.log' % datetime.date.today().isoformat()), 'a')


def read_until(s, marker=b'nsh> ', timeout=8.0):
    buf = b''
    t0 = time.time()
    while time.time() - t0 < timeout:
        chunk = s.read(4096)
        if chunk:
            buf += chunk
            if buf.rstrip().endswith(marker.rstrip()):
                break
    return buf.decode('utf-8', 'replace')


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    port = sys.argv[1]
    args = sys.argv[2:]
    usb = 'ACM' in port
    baud = 115200 if usb else 57600
    if args[:1] == ['-i']:
        os.execvp(shutil.which('picocom') or 'picocom', ['picocom', '-b', str(baud), '--imap', 'lfcrlf', port])
    log = log_open()
    s = serial.Serial(port, baud, timeout=0.2)
    log.write('\n===== %s %s @%d\n' % (datetime.datetime.now().isoformat(timespec='seconds'), port, baud))
    if args[:1] == ['--boot']:
        secs = float(args[1]) if len(args) > 1 else 20
        print('== listening %g s: press RESET (B901) now' % secs)
        t0 = time.time()
        while time.time() - t0 < secs:
            d = s.read(4096)
            if d:
                txt = d.decode('utf-8', 'replace')
                sys.stdout.write(txt)
                sys.stdout.flush()
                log.write(txt)
        return
    # get a prompt (on USB, three CRs make cdcacm_autostart start nshterm)
    s.write(b'\r\r\r' if usb else b'\r')
    time.sleep(0.8 if usb else 0.3)
    s.write(b'\r')
    banner = read_until(s, timeout=4)
    if 'nsh>' not in banner:
        print('!! no "nsh>" prompt on %s. UART: check TX/RX crossing (CN602 pin 2 -> adapter RX), 57600, 3.3 V. '
              'USB: close QGC / mavlink tools that hold the port.' % port)
        print(banner[-500:])
        sys.exit(1)
    for cmd in (args or BRINGUP):
        s.write(cmd.encode() + b'\r')
        out = read_until(s, timeout=15 if cmd.startswith(('i2cdetect', 'dmesg')) else 8)
        block = '\n$ %s\n%s' % (cmd, out)
        print(block)
        log.write(block)
    log.close()


if __name__ == '__main__':
    main()
