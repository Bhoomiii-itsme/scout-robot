import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "agent_nodes"))

import pytest  # noqa: E402

from intent_parser import IntentParser  # noqa: E402

P = IntentParser()


@pytest.mark.parametrize(
    "text,kind",
    [
        ("Go to the door", "NAVIGATE"),
        ("go to the doors please", "NAVIGATE"),
        ("go to 2.0, 1.5", "NAVIGATE"),
        ("What do you see?", "PERCEIVE"),
        ("look around", "PERCEIVE"),
        ("what do you observe", "PERCEIVE"),
        ("what can you see", "PERCEIVE"),
        ("what do you notice?", "PERCEIVE"),
        ("what did you see", "STATUS"),
        ("What have you observed?", "STATUS"),
        ("any hazards?", "STATUS"),
        ("Switch to autonomous mode", "MODE"),
        ("switch to human monitoring mode", "MODE"),
        ("take manual control", "MODE"),
        ("STOP", "STOP"),
        ("", "UNKNOWN"),
        ("tell me a joke", "UNKNOWN"),
        ("where is the person?", "WHERE"),
        ("where did you see a bottle", "WHERE"),
    ],
)
def test_kinds(text, kind):
    assert P.parse(text).kind == kind


def test_details():
    assert P.parse("go to the door").target == "door"
    assert P.parse("go to 2.0, 1.5").xy == (2.0, 1.5)
    assert P.parse("switch to autonomous mode").autonomous is True
    assert P.parse("switch to human monitoring mode").autonomous is False
    assert P.parse("Where's the chair?").target == "chair"
