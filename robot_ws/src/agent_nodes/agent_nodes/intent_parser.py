"""Turns an operator sentence into a structured intent (no ROS, no LLM needed).

The spec says an LLM extracts the intent. This rule-based parser works offline
and is the default; pass `llm_parser` to try an LLM first and fall back here.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Callable, Optional, Tuple


@dataclass(frozen=True)
class Intent:
    kind: str  # NAVIGATE | PERCEIVE | STATUS | WHERE | MODE | STOP | UNKNOWN
    target: Optional[str] = None  # object label for NAVIGATE
    xy: Optional[Tuple[float, float]] = None  # map coordinates for NAVIGATE
    autonomous: Optional[bool] = None  # for MODE: True=autonomous, False=human


_NUM = r"-?\d+(?:\.\d+)?"
_STOP = re.compile(r"\b(stop|halt|freeze|abort|cancel)\b")
_MODE_AUTO = re.compile(r"\b(autonomous|autonomy|auto mode|self[- ]directed|take over)\b")
_MODE_HUMAN = re.compile(
    r"\b(human|manual|supervised|monitoring|override|take control|i'?ll drive|let me)\b"
)
# "hazards / dangers / alerts / is it safe" added so the operator can ask what
# the robot has flagged; they are answered from the same memory as STATUS.
_STATUS = re.compile(
    r"\b(observed|have you (?:seen|noticed)|seen so far|summar\w*|report|status|history|"
    r"what did you (?:see|find)|hazards?|dangers?|alerts?|anything wrong|is it safe)\b"
)
# "what do you observe / notice", "what can you see" (5 Dec 2026: "what do you observe" was not understood)
_PERCEIVE = re.compile(
    r"\b(what (?:do|can|did) you (?:\w+ )?(?:see|observe|notice)|what'?s (?:around|there|nearby|in front)|"
    r"scan|look around|take a look|describe|what is around)\b"
)
# "where is the person?", "where did you see a bottle", "where are the chairs" -> answered from memory
_WHERE = re.compile(
    r"\bwhere(?:'s| is| are| was| were| did you (?:see|find|last see)| have you seen)\s+(?:the |a |an |my |any )?"
    r"([a-z][a-z ]*?)(?: (?:you saw|last seen|seen))?\s*\??$"
)
_NAV = re.compile(
    r"\b(?:go to|goto|go towards|move to|navigate to|head to|drive to|walk to|investigate|check out|check)\b\s*(.*)"
)


class IntentParser:
    def __init__(self, llm_parser: Optional[Callable[[str], Optional[Intent]]] = None) -> None:
        self._llm_parser = llm_parser

    def parse(self, text: str) -> Intent:
        if self._llm_parser is not None:
            try:
                intent = self._llm_parser(text)
                if intent is not None and intent.kind != "UNKNOWN":
                    return intent
            except Exception:
                pass  # fall back to rules
        return self._rules(text)

    def _rules(self, text: str) -> Intent:
        t = re.sub(r"\s+", " ", (text or "").strip().lower())
        if not t:
            return Intent("UNKNOWN")

        if _STOP.search(t):
            return Intent("STOP")

        # Mode switching ("switch to autonomous mode", "take manual control").
        # Checked before navigation so "check autonomous mode" is not a goal.
        if _MODE_AUTO.search(t) and not _MODE_HUMAN.search(t.replace("take over", "")):
            return Intent("MODE", autonomous=True)
        if _MODE_HUMAN.search(t) and re.search(r"\b(mode|control|switch|override|drive)\b", t):
            return Intent("MODE", autonomous=False)

        if _STATUS.search(t):
            return Intent("STATUS")
        w = _WHERE.search(t)
        if w:
            return Intent("WHERE", target=w.group(1).strip())
        if _PERCEIVE.search(t):
            return Intent("PERCEIVE")

        m = _NAV.search(t)
        if m:
            rest = m.group(1).strip(" .!?")
            xy = re.search(rf"({_NUM})\s*(?:,|and|\s)\s*({_NUM})", rest)
            if xy:
                return Intent("NAVIGATE", xy=(float(xy.group(1)), float(xy.group(2))))
            label = re.sub(r"^(?:the|a|an|that|this|nearest|closest)\s+", "", rest)
            label = re.sub(r"\s+(?:please|now)$", "", label).strip()
            if label.endswith("s") and not label.endswith("ss"):
                label = label[:-1]  # "doors" -> "door"
            if label:
                return Intent("NAVIGATE", target=label)

        return Intent("UNKNOWN")
