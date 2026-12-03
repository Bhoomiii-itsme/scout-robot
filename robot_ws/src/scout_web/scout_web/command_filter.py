"""The one motion rule shared by every remote link (web page, LoRa, ...).

A remote link may only publish operator TEXT on /user_query. Text that would make the robot move
(NAVIGATE, or switching to AUTONOMOUS mode, parsed with the same IntentParser query_node uses) is
refused unless ALL of these hold:
  * the link's own allow_motion flag is true (a read-only node parameter, default false),
  * /cmd_vel_gate/state is FORWARDING,
  * /base_controller/motors_enabled is True and was heard less than 3 s ago.
Anything unknown counts as locked. "stop" is always allowed.
"""
from __future__ import annotations

from typing import List, Optional, Tuple

try:
    from agent_nodes.intent_parser import IntentParser
except Exception:  # pragma: no cover
    IntentParser = None

_SAFE_WORDS = ('stop', 'halt', 'freeze', 'abort', 'cancel', 'what do you see', 'status', 'hazard',
               'observed', 'report', 'look around', 'scan', 'describe')


class MotionGuard:
    def __init__(self, allow_motion: bool) -> None:
        self.allow_motion = bool(allow_motion)
        self.parser = IntentParser() if IntentParser is not None else None

    def classify(self, text: str) -> Tuple[str, bool]:
        """Return (intent kind, would_move)."""
        if self.parser is not None:
            intent = self.parser.parse(text)
            kind = intent.kind
            moves = kind == 'NAVIGATE' or (kind == 'MODE' and bool(intent.autonomous))
            return kind, moves
        low = text.lower()            # no parser: only clearly harmless text passes
        return 'UNKNOWN', not any(w in low for w in _SAFE_WORDS)

    def lock_reasons(self, gate: str, motors: Optional[bool], motors_age_s: float) -> List[str]:
        reasons = []
        if not self.allow_motion:
            reasons.append('remote motion commands are off (allow_motion_commands:=false)')
        if gate != 'FORWARDING':
            reasons.append(f'cmd_vel_gate is {gate}')
        if motors is not True or motors_age_s > 3.0:
            reasons.append('base motors locked' if motors is False else 'base motor state unknown')
        return reasons


def clean_text(text: str, limit: int = 200) -> str:
    return ' '.join((text or '').split())[:limit]
