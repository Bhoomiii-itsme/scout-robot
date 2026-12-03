#!/usr/bin/env python3
"""Test helper: plays the operator end of the radio link on a serial port and checks the robot's answers.
  python3 test_lora_operator.py /dev/pts/B
Sends: status request, a perception question, a motion command (must be REFUSED while locked), stop,
then the explore answer (yes must NOT unlock anything; STOP withdraws it)."""
import os
import sys
import time

import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scout_web'))
from radio_proto import frame, parse_status, unframe  # noqa: E402

port = serial.Serial(sys.argv[1], 115200, timeout=0.2)
time.sleep(2.0)                  # opening the port resets an ESP32 bridge
port.reset_input_buffer()
got = []


def listen(sec):
    end = time.time() + sec
    buf = b''
    while time.time() < end:
        buf += port.read(256)
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            body = unframe(line.decode('ascii', 'replace'))
            print('  <-', line.decode().strip(), '' if body else '(BAD CHECKSUM)')
            if body:
                got.append(body)
                if body.startswith('S '):
                    print('     status:', parse_status(body))


port.write(b'#RSSI -48\n')   # an ESP32 bridge notice: must never be treated as a command
for cmd in ['?', 'Q what do you see?', 'Q go to the door', 'Q switch to autonomous mode', 'X', 'D', 'Q go to 1.0 2.0']:
    line = frame(cmd)
    print('->', line)
    port.write(line.encode() + b'\n')
    listen(3.0)
port.write(b'garbage line without checksum\n')
port.write((frame('Q stop')[:-1] + '0\n').encode())   # corrupted checksum: must be ignored
listen(2.0)
acks = [b for b in got if b.startswith('K ')]
print('ACKS:', acks)
nav_refused = sum(1 for b in acks if b.startswith('K no locked'))
print('PASS' if nav_refused == 3 else 'CHECK', f'- {nav_refused} motion commands refused (expected 3: go to the door, autonomous mode, go to 1.0 2.0)')

# ---- explore question: "yes" must leave both locks on; STOP withdraws the approval
def last_status():
    st = [parse_status(b) for b in got if b.startswith('S ')]
    return st[-1] if st else {}


prompts = [b for b in got if b.startswith('P ')]
print('PROMPTS:', prompts)
for cmd in ['E Y', '?']:
    port.write(frame(cmd).encode() + b'\n'); listen(2.5)
s1 = last_status()
ok_yes = any(b == 'K ok explore' for b in got) and s1.get('explore') == 'APPROVED' and s1.get('locked') is True \
    and s1.get('gate') == 'LOCKED'
print('PASS' if ok_yes else 'FAIL', f'- explore yes: approved, still locked ({s1})')
for cmd in ['X', '?']:
    port.write(frame(cmd).encode() + b'\n'); listen(2.5)
s2 = last_status()
print('PASS' if s2.get('explore') == 'NOT_YET' else 'FAIL', f'- STOP withdraws the approval ({s2.get("explore")})')
print('network token:', s2.get('net'))
