"""Radio line protocol shared by the robot (radio_link node) and the tests. Pure Python, no ROS.
The operator website implements the same rules in docs/operator.js.

One ASCII line per packet:  <body>*XX   (XX = XOR of the body bytes, two hex digits).
See radio_link.py for the message types.
"""
from __future__ import annotations

from typing import Optional


def checksum(body: str) -> str:
    c = 0
    for ch in body.encode('ascii', 'replace'):
        c ^= ch
    return f'{c:02X}'


def frame(body: str, max_line: int = 200) -> str:
    body = body.encode('ascii', 'replace').decode('ascii').replace('*', ' ').replace('\n', ' ').replace('\r', ' ')
    body = body[:max_line - 3]
    return f'{body}*{checksum(body)}'


def unframe(line: str) -> Optional[str]:
    line = line.strip()
    if len(line) < 4 or line[-3] != '*':
        return None
    body, cs = line[:-3], line[-2:]
    return body if checksum(body) == cs.upper() else None


def rylr_send(address: int, line: str) -> bytes:
    """REYAX RYLR89x/RYLR998 AT framing."""
    data = line.encode('ascii')
    return f'AT+SEND={int(address)},{len(data)},'.encode() + data + b'\r\n'


def rylr_parse(raw: str):
    """'+RCV=<addr>,<len>,<data>,<rssi>,<snr>' -> (data, rssi) or (None, None)."""
    raw = raw.strip()
    if not raw.startswith('+RCV='):
        return None, None
    parts = raw[5:].split(',')
    if len(parts) < 5:
        return None, None
    try:
        rssi = int(parts[-2])
    except ValueError:
        rssi = None
    return ','.join(parts[2:-2]), rssi


def parse_status(body: str) -> dict:
    """'S 12 L1 GL FO MH EW N192.168.55.1 P1.20,-0.40,90 V0.00' -> dict."""
    out = {}
    toks = body.split()
    if len(toks) > 1:
        out['seq'] = toks[1]
    for t in toks[2:]:
        k, v = t[0], t[1:]
        if k == 'L':
            out['locked'] = v == '1'
        elif k == 'G':
            out['gate'] = {'L': 'LOCKED', 'F': 'FORWARDING', 'S': 'STOPPED'}.get(v, 'UNKNOWN')
        elif k == 'F':
            out['safety'] = {'O': 'OK', 'S': 'STOP'}.get(v, 'UNKNOWN')
        elif k == 'M':
            out['mode'] = {'A': 'AUTONOMOUS_AGENT', 'H': 'HUMAN_MONITORING'}.get(v, 'UNKNOWN')
        elif k == 'E':
            out['explore'] = {'-': 'NOT_READY', 'W': 'WAITING', 'Y': 'APPROVED', 'N': 'NOT_YET'}.get(v, 'UNKNOWN')
        elif k == 'B':
            out['master_lock'] = v == '1'
        elif k == 'N':
            out['net'] = [] if v in ('', '-') else v.split(',')
        elif k == 'P':
            try:
                x, y, yaw = (float(a) for a in v.split(','))
                out['pose'] = [x, y, yaw]
            except ValueError:
                pass
        elif k == 'V':
            try:
                out['v'] = float(v)
            except ValueError:
                pass
    return out


def split_text(text: str, size: int, max_parts: int = 4):
    """Split text into <= max_parts pieces of <= size ASCII bytes, preferring word boundaries."""
    text = ' '.join((text or '').encode('ascii', 'replace').decode('ascii').split())
    parts = []
    while text and len(parts) < max_parts:
        if len(text) <= size:
            parts.append(text)
            break
        cut = text.rfind(' ', 0, size)
        cut = cut if cut > size // 2 else size
        parts.append(text[:cut])
        text = text[cut:].lstrip()
    if text and len(parts) == max_parts and not parts[-1].endswith(text[-1:]):
        parts[-1] = parts[-1][:size - 3] + '...'
    return parts or ['']
