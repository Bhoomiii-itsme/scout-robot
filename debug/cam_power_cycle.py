#!/usr/bin/env python3
"""Software unplug/replug of the RealSense L515: switch its USB hub port off and on again.

Why (4 Dec 2026): after a Jetson cold boot the L515 often enumerates but streams nothing (0 Hz colour, depth,
gyro). librealsense's hardware reset (cam_reset:=true) did not help; pulling and re-plugging the cable did.
The L515 sits on port 3 of a VIA USB 3.1 hub (2109:0822, USB 2 twin 2109:2822). Both hubs report PER-PORT
power switching, so ClearPortFeature(PORT_POWER) on that one port is the same as pulling the cable, and nothing
else on the hub (the ESP-NOW radio is on port 2) is touched.

RESULT OF THE FIRST REAL TEST (4 Dec 2026, 15:23): it does NOT work on this hub. The hub accepts the
PORT_POWER requests but the L515 never left the bus (VBUS stays on; only the data link drops), and after the
reconnect the camera was in exactly the cold-boot failure: colour ~11 Hz, depth 0 Hz, until a physical replug.
So boot does not use it any more (CAM_POWER_CYCLE=false in scout_boot.sh). It would only help behind a hub that
really switches VBUS (check: the script prints "camera dropped off the bus").

Run as root where /dev/bus/usb is writable (the scout_auto container is privileged):
    python3 cam_power_cycle.py            # cycle, then wait for the camera to come back
    python3 cam_power_cycle.py --dry-run  # only show which hub ports would be switched
Exit 0 = the L515 is back (prints its USB speed), 1 = it did not come back, 2 = no hub port found.
Nothing must be streaming from the camera while this runs (stop the stack first).
"""
import ctypes
import fcntl
import glob
import json
import os
import struct
import sys
import time

L515 = ('8086', '0b64')
STATE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'state', 'cam_hub_port.json')
USBDEVFS_CONTROL = 0xC0185500          # _IOWR('U', 0, struct usbdevfs_ctrltransfer), 64-bit
CLEAR_FEATURE, SET_FEATURE, PORT_POWER = 1, 3, 8
SYS = '/sys/bus/usb/devices'


def rd(path, default=''):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return default


def find_l515():
    for d in glob.glob(SYS + '/*'):
        if (rd(d + '/idVendor'), rd(d + '/idProduct')) == L515:
            return os.path.basename(d)
    return None


def hub_of(dev):
    """'2-3.3' -> ('2-3', 3); '2-3' -> ('usb2', 3) (root hub ports are not switched here)."""
    parent, _, port = dev.rpartition('.')
    return (parent, int(port)) if parent else (None, None)


def twin_hubs(hub):
    """The hub itself plus its USB 2 / USB 3 twin (same vendor and serial, other bus): one plug = both."""
    out = [hub]
    v, s = rd(f'{SYS}/{hub}/idVendor'), rd(f'{SYS}/{hub}/serial')
    for d in glob.glob(SYS + '/*'):
        n = os.path.basename(d)
        if n != hub and ':' not in n and rd(d + '/bDeviceClass') == '09' and \
                rd(d + '/idVendor') == v and rd(d + '/serial') == s and not n.startswith('usb'):
            out.append(n)
    return out


def port_power(hub, port, on):
    path = '/dev/bus/usb/%03d/%03d' % (int(rd(f'{SYS}/{hub}/busnum')), int(rd(f'{SYS}/{hub}/devnum')))
    buf = ctypes.create_string_buffer(1)
    ct = struct.pack('BBHHHIxxxxQ', 0x23, SET_FEATURE if on else CLEAR_FEATURE, PORT_POWER, port, 0, 1000,
                     ctypes.addressof(buf))
    with open(path, 'rb+', buffering=0) as f:
        fcntl.ioctl(f, USBDEVFS_CONTROL, bytearray(ct))


def main():
    dry = '--dry-run' in sys.argv
    dev = find_l515()
    if dev:
        hub, port = hub_of(dev)
        if hub:
            os.makedirs(os.path.dirname(STATE), exist_ok=True)
            with open(STATE, 'w') as f:
                json.dump({'hub_vendor': rd(f'{SYS}/{hub}/idVendor'), 'hub_serial': rd(f'{SYS}/{hub}/serial'),
                           'hub': hub, 'port': port}, f)
    else:
        # camera not on the bus at all: use the port it was last seen on
        try:
            with open(STATE) as f:
                st = json.load(f)
            hub, port = st['hub'], st['port']
            if rd(f'{SYS}/{hub}/serial') != st['hub_serial']:
                hub = None
        except (OSError, ValueError, KeyError):
            hub = None
    if not hub:
        print('cam_power_cycle: L515 not behind a switchable hub port (and no saved port)')
        return 2
    hubs = twin_hubs(hub)
    print(f'cam_power_cycle: L515 {"at " + dev if dev else "not on the bus"}; port {port} of hubs {", ".join(hubs)}'
          f' (speed now {rd(f"{SYS}/{dev}/speed", "-") if dev else "-"} Mb/s)')
    if dry:
        return 0
    for h in hubs:
        port_power(h, port, False)
    time.sleep(3.0)                       # long enough for the L515 to lose power completely
    gone = find_l515() is None
    for h in hubs:
        port_power(h, port, True)
    print(f'cam_power_cycle: port off for 3 s ({"camera dropped off the bus" if gone else "WARNING: camera stayed on the bus: the hub may not really cut power"}), on again')
    t0 = time.time()
    while time.time() - t0 < 20:
        dev = find_l515()
        if dev and glob.glob(f'{SYS}/{dev}:1.*'):
            time.sleep(2.0)               # let uvcvideo / hid bind before librealsense opens it
            speed = rd(f'{SYS}/{dev}/speed')
            print(f'cam_power_cycle: L515 back at {dev} after {time.time() - t0:.1f} s, {speed} Mb/s'
                  + ('' if speed.startswith('5000') or speed.startswith('10000') else
                     '  WARNING: USB 2 speed: depth falls back to 320x240, re-seat the cable'))
            return 0
        time.sleep(0.5)
    print('cam_power_cycle: L515 did not come back within 20 s')
    return 1


if __name__ == '__main__':
    sys.exit(main())
