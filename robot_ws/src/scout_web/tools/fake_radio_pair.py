#!/usr/bin/env python3
"""Test helper: two linked pseudo-serial ports, like two LoRa radios in range of each other.
Prints the two device paths, then relays bytes both ways until killed.
  python3 fake_radio_pair.py   ->  /dev/pts/A  /dev/pts/B
Run radio_link on A (-p port:=/dev/pts/A) and the test operator on B."""
import os
import select
import sys
import tty

m1, s1 = os.openpty()
m2, s2 = os.openpty()
for s in (s1, s2):
    tty.setraw(s)
print(os.ttyname(s1), os.ttyname(s2), flush=True)
pipe = {m1: m2, m2: m1}
while True:
    r, _, _ = select.select([m1, m2], [], [])
    for fd in r:
        try:
            data = os.read(fd, 1024)
        except OSError:
            sys.exit(0)
        os.write(pipe[fd], data)
