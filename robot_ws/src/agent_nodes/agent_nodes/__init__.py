"""Agent layer: ROS-independent decision engine + thin ROS2 nodes.

Only the engine is imported here so it can be unit-tested without ROS2.
Nodes (entry points in setup.py):
  decision_node -> ros_node:main      query_node -> query_node:main
  action_node   -> action_node:main   alert_node -> alert_node:main
"""

from .decision_engine import (
    AgentDecision,
    AgentMode,
    DecisionEngine,
    DecisionType,
    EventRecord,
    NavResult,
    Pose2D,
    SemanticObject,
    SemanticScene,
)

__all__ = [
    "AgentDecision",
    "AgentMode",
    "DecisionEngine",
    "DecisionType",
    "EventRecord",
    "NavResult",
    "Pose2D",
    "SemanticObject",
    "SemanticScene",
]
