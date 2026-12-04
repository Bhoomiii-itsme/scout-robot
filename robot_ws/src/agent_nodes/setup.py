from glob import glob

from setuptools import setup

package_name = "agent_nodes"

setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Capstone Team",
    maintainer_email="194589962+Bhoomiii-itsme@users.noreply.github.com",
    description="Decision / action / query / alert nodes of the scout robot",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "decision_node = agent_nodes.ros_node:main",
            "action_node = agent_nodes.action_node:main",
            "query_node = agent_nodes.query_node:main",
            "alert_node = agent_nodes.alert_node:main",
            "goal_mux = agent_nodes.goal_mux:main",
            "frontier_explorer = agent_nodes.frontier_explorer:main",
            "object_memory = agent_nodes.object_memory:main",
            "semantic_bridge = agent_nodes.semantic_bridge:main",
            "agent_system = agent_nodes.agent_system:main",
        ],
    },
)
