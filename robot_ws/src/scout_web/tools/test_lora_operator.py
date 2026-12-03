#!/usr/bin/env python3
"""Test helper: plays the operator end of the LoRa link on a serial port and checks the robot's answers.
  python3 test_lora_operator.py /dev/pts/B
Sends: status request, a perception question, a motion command (must be REFUSED while locked), stop."""
import os
import sys
import time

import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scout_web'))
from lora_proto import frame, parse_status, unframe  # noqa: E402

port = serial.Serial(sys.argv[1], 9600, timeout=0.2)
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
