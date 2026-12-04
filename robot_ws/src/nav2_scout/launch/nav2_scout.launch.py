"""Nav2 for the scout robot.

Starts: controller_server, planner_server, behavior_server, bt_navigator,
velocity_smoother, lifecycle_manager and (optionally) depthimage_to_laserscan.

  ros2 launch nav2_scout nav2_scout.launch.py                  # no-map mode (default)
  ros2 launch nav2_scout nav2_scout.launch.py mode:=map        # when /map + map->odom work

cmd_vel chain (SAFETY GATE added 3 Dec 2026):
  controller_server -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_nav2 --\
  behavior_server (spin/wait) ------------------------------> /cmd_vel_nav2 --+-> cmd_vel_gate -> /cmd_vel -> base_controller
Nav2 never publishes /cmd_vel itself. cmd_vel_gate forwards nothing unless started with
enable_motion:=true (read-only), and caps speed at 0.25 m/s. base_controller has its own
independent motors_enabled lock, so BOTH must be unlocked before a wheel turns.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LIFECYCLE_NODES = [
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "velocity_smoother",
]


def _launch_setup(context, *args, **kwargs):
    share = get_package_share_directory("nav2_scout")
    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    if mode not in ("odom", "map"):
        raise RuntimeError(f"mode must be 'odom' or 'map', got {mode!r}")

    params_file = LaunchConfiguration("params_file").perform(context).strip()
    if not params_file:
        params_file = os.path.join(share, "config", f"nav2_params_{mode}.yaml")
    bt_xml = os.path.join(share, "behavior_trees", "navigate_no_backup.xml")
    bt_ntp_xml = os.path.join(share, "behavior_trees", "navigate_through_poses_no_backup.xml")
    log_level = LaunchConfiguration("log_level").perform(context)
    autostart = LaunchConfiguration("autostart").perform(context).lower() == "true"

    # Later entries override the file: the BT path depends on where the package is installed.
    nav_params = [params_file, {"default_nav_to_pose_bt_xml": bt_xml, "default_nav_through_poses_bt_xml": bt_ntp_xml}]
    log_args = ["--ros-args", "--log-level", log_level]

    def server(package, executable, name, params, remaps=None):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            parameters=params,
            arguments=log_args,
            remappings=remaps or [],
        )

    actions = [
        server("nav2_controller", "controller_server", "controller_server", [params_file],
               [("cmd_vel", "cmd_vel_nav")]),
        server("nav2_planner", "planner_server", "planner_server", [params_file]),
        server("nav2_behaviors", "behavior_server", "behavior_server", [params_file],
               [("cmd_vel", "/cmd_vel_nav2")]),
        server("nav2_bt_navigator", "bt_navigator", "bt_navigator", nav_params),
        server("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother", [params_file],
               [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "/cmd_vel_nav2")]),
        # The only autonomy publisher of /cmd_vel. Locked unless enable_motion:=true.
        Node(
            package="scout_safety",
            executable="cmd_vel_gate",
            name="cmd_vel_gate",
            output="screen",
            arguments=log_args,
            parameters=[{
                "motion_enabled": LaunchConfiguration("enable_motion").perform(context).lower() == "true",
                "require_release": LaunchConfiguration("require_release").perform(context).lower() == "true",
                "input_topic": "/cmd_vel_nav2",
                # operator drive buttons + explorer back-up/turn: same release + safety rules, no goal needed
                "extra_inputs": ["/cmd_vel_operator", "/cmd_vel_recovery"],
                "nav_active_topic": "/goal_mux/active",   # Nav2 output only while a goal is active
                "output_topic": "/cmd_vel",
                "max_linear": 0.25,
                "max_angular": 1.2,
            }],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            arguments=log_args,
            parameters=[{
                "use_sim_time": False,
                "autostart": autostart,
                "node_names": LIFECYCLE_NODES,
                # The Xavier is heavily loaded (SLAM + VLM); the default 4 s bond timeout
                # can expire while a server is still starting.
                "bond_timeout": 10.0,
            }],
        ),
        # Floor drop / blind camera / lost localisation / battery -> /safety/stop (gate + goal_mux obey it)
        Node(
            condition=IfCondition(LaunchConfiguration("use_safety_monitor")),
            package="scout_safety",
            executable="safety_monitor",
            name="safety_monitor",
            output="screen",
            arguments=log_args,
            parameters=[{
                "depth_topic": LaunchConfiguration("depth_topic").perform(context),
                "camera_info_topic": LaunchConfiguration("depth_info_topic").perform(context),
                "floor_check": LaunchConfiguration("floor_check").perform(context).lower() in ("true", "1"),
            }],
        ),
        # Depth image -> 2D scan for the costmaps. One thin horizontal band of the L515 depth
        # image: keeps the floor out of the scan as long as the camera is level (README, check 4).
        Node(
            condition=IfCondition(LaunchConfiguration("use_depth_to_scan")),
            package="depthimage_to_laserscan",
            executable="depthimage_to_laserscan_node",
            name="depthimage_to_laserscan",
            output="screen",
            remappings=[
                ("depth", LaunchConfiguration("depth_topic")),
                ("depth_camera_info", LaunchConfiguration("depth_info_topic")),
                ("scan", "/scan"),
            ],
            parameters=[{
                "scan_time": 0.1,
                "range_min": 0.30,    # L515 is unreliable closer than ~0.3 m
                "range_max": 3.5,
                "scan_height": int(float(LaunchConfiguration("scan_height").perform(context))),
                "output_frame": LaunchConfiguration("scan_frame").perform(context),
            }],
        ),
        # Depth image -> 3-D point cloud for the costmaps' body box (floor to 2 cm above the camera).
        Node(
            condition=IfCondition(LaunchConfiguration("use_obstacle_cloud")),
            package="rtabmap_util",
            executable="point_cloud_xyz",
            name="obstacle_cloud",
            output="screen",
            remappings=[
                ("depth/image", LaunchConfiguration("depth_topic")),
                ("depth/camera_info", LaunchConfiguration("depth_info_topic")),
                ("cloud", "/camera/obstacle_cloud"),
            ],
            parameters=[{
                "decimation": 4,
                "voxel_size": 0.02,
                "min_depth": 0.25,
                "max_depth": 3.0,
                "approx_sync": True,
            }],
        ),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="odom",
                              description="odom = no map needed (default); map = use /map + map->odom"),
        DeclareLaunchArgument("params_file", default_value="",
                              description="override the parameter file (default depends on mode)"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("use_depth_to_scan", default_value="true",
                              description="false if another node already publishes /scan"),
        DeclareLaunchArgument("depth_topic",
                              default_value="/camera/aligned_depth_to_color/image_raw"),
        DeclareLaunchArgument("depth_info_topic",
                              default_value="/camera/color/camera_info",
                              description="aligned depth uses the colour intrinsics"),
        DeclareLaunchArgument("use_obstacle_cloud", default_value="true",
                              description="depth point cloud for the costmaps (floor to 2 cm above the camera)"),
        DeclareLaunchArgument("scan_height", default_value="10",
                              description="rows of the depth image used for the scan"),
        DeclareLaunchArgument("scan_frame", default_value="camera_color_frame",
                              description="x-forward frame at the colour sensor (depth is aligned to colour)"),
        DeclareLaunchArgument("use_safety_monitor", default_value="true",
                              description="floor-drop / blind-camera / localisation / battery stop"),
        # OFF since 4 Dec 2026 (operator's request): no stop for floor drops / stair or table edges. The blind-camera,
        # localisation and battery stops stay. floor_check:=true brings the floor check back.
        DeclareLaunchArgument("floor_check", default_value="false",
                              description="true = stop at floor drops (stairs, table edges) seen in the depth image"),
        DeclareLaunchArgument("enable_motion", default_value="false",
                              description="SAFETY: false = cmd_vel_gate forwards nothing to /cmd_vel"),
        DeclareLaunchArgument("require_release", default_value="true",
                              description="true = even with enable_motion, forward only while the operator has "
                                          "released motion (/motion/release from radio_link)"),
        OpaqueFunction(function=_launch_setup),
    ])
