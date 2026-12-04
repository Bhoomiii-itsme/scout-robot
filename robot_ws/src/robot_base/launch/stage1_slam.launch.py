"""Stage 1 SLAM bring-up -- launch-file twin of /workspace/stage1_slam_with_rtabmap_cam_15_depth_30.sh

    base_controller (wheel odom, MOTOR LOCK)  ->  /wheel/odom ---------------\
    robot_state_publisher (URDF body frames)                                  |
    realsense L515  color 640x480@15, depth 640x480@30, IMU (unite=2)         |
        -> rgbd_odometry (frame base_link, no TF) -> /vo --------------------+--> EKF -> /odometry/filtered
        -> /camera/imu (gyro yaw rate) --------------------------------------/      + TF odom->base_footprint
    rtabmap (odom from TF, frame base_footprint) -> TF map->odom

Every node setting below is copied from the working .sh (checked 3 Dec 2026). The old
launch file differed in: colour 30 fps (aligned depth fell to ~4 Hz, VO to ~4 Hz),
rgbd_odometry frame/QoS/approx_sync_max_interval, rtabmap QoS/extra params, start order,
and it had no check for nodes left over from an earlier run.

Start order mirrors the script (camera before VO, VO before EKF, EKF before rtabmap)
using fixed delays (the script waited for each topic).

Arguments
  use_ekf:=true          false = no VO/EKF; base_controller publishes odom->base_footprint
  use_rtabmap:=true
  delete_db:=true        same as the script without KEEP_DB=1 (rtabmap -d)
  serial_port:=/dev/ttyTHS0
  track_width:=0.32      effective skid-steer track (URDF keeps the geometric 0.205)
  motors_enabled:=false  MOTOR LOCK. false = base_controller only ever sends v,0.000,0.000
  cam_fps:=15  depth_fps:=30
  check_running:=true    refuse to start if Stage-1 nodes are already running
  vo_gpu:=off            rgbd_odometry on the GPU (rtabmap links CUDA OpenCV): off | gftt (corner
                         detection) | gftt_orb (+ ORB descriptors) | flow (GPU optical-flow matching)
  rtabmap_gpu:=false     true = rtabmap's own keypoint detection (GFTT) on the GPU too
                         Default off: each GPU process adds a ~400 MB CUDA context to the shared
                         RAM, and with Nav2 + the VLM running the VLM then cannot load (3 Dec 2026).
  vo_decimation:=2       rgbd_odometry Odom/ImageDecimation: features on a half-size image. With the full
                         stack + VLM, VO went 3.2 -> 7.5-8 Hz, inliers ~237 (3 Dec 2026). 1 = full size.
  vo_features:=600       rgbd_odometry Vis/MaxFeatures
  gyro_bias:=true        gyro_bias node learns the L515 gyro offset while the robot stands still; the EKF reads
                         /camera/imu_unbiased (heading drift at rest 2.1 deg/min -> ~0, 4 Dec 2026)
  odom_lin_var:=0.01  odom_ang_var:=0.005   rtabmap odom_tf_*_variance: how far odometry may be off between map
                         nodes; realistic values let rtabmap accept loop closures that correct drift
  odom_mode:=ekf         ekf = wheels + VO + gyro fused by the EKF (robot driving).
                         handheld = robot/camera CARRIED by hand for mapping: wheels do not turn, so the
                         EKF would see "not moving" and smear the map. VO alone owns odom->base_footprint
                         (published on /odometry/filtered), auto-resets after it gets lost, no EKF.
  grid_3d:=false         (default changed 4 Dec 2026: 2-D grid + ray tracing maps far cleaner, see rtabmap params)
                         rtabmap Grid/3D: keep 3-D coloured points in the map cloud (/cloud_map has real
                         heights + camera colours, used by the web map's colour views). /map is unchanged.
  grid_raytracing:=true  rtabmap Grid/RayTracing: mark the floor between the camera and obstacles as free.
                         Works only with grid_3d:=false: 3-D ray tracing needs OctoMap, not in this build.
  grid_ground:=0.03      Grid/MaxGroundHeight: points below this are floor (no normals segmentation)
  grid_range:=3.0        Grid/RangeMax (was 4): L515 floor points past 3 m are too noisy
"""

import datetime
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, Shutdown, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RGB_TOPIC = '/camera/color/image_raw'
DEPTH_TOPIC = '/camera/aligned_depth_to_color/image_raw'
INFO_TOPIC = '/camera/color/camera_info'

STAGE1_NODES = {'/base_controller', '/robot_state_publisher', '/camera/camera',
                '/rgbd_odometry', '/ekf_filter_node', '/rtabmap', '/gyro_bias'}
SLAM_NODES = {'/rgbd_odometry', '/ekf_filter_node', '/rtabmap'}

# start delays (s) -- roughly the script's timeline once the camera is up
T_CAMERA, T_VO, T_EKF, T_RTABMAP = 2.0, 14.0, 20.0, 26.0
# part:=base starts only base controller + robot model + camera (+ gyro_bias); part:=slam only VO, EKF and rtabmap,
# with the delays counted from its own start. stack.sh starts them one after the other and waits until the camera
# really streams in between: the Jetson froze (CPU watchdog reset, 4 Dec 2026) right as everything started at once.


def _arg(context, name):
    return LaunchConfiguration(name).perform(context)


def _true(context, name):
    return _arg(context, name).lower() in ('true', '1', 'yes')


def preflight(context):
    """Same checks as the script's pre-flight block."""
    acts = []
    if datetime.datetime.now().year < 2024:
        acts.append(LogInfo(msg=f'WARNING: system clock reads {datetime.datetime.now()}. '
                                'Set it on the host BEFORE launching (sudo date -s ...).'))
    if _true(context, 'check_running'):
        try:
            out = subprocess.run(['ros2', 'node', 'list'], capture_output=True,
                                 text=True, timeout=20).stdout.split()
        except Exception as e:  # noqa: BLE001
            out = []
            acts.append(LogInfo(msg=f'pre-flight: could not list nodes ({e}); continuing'))
        mine = {'all': STAGE1_NODES, 'slam': SLAM_NODES}.get(_arg(context, 'part'), STAGE1_NODES - SLAM_NODES)
        clash = sorted(mine.intersection(out))
        if clash:
            acts += [LogInfo(msg='ERROR: Stage-1 nodes are already running: ' + ', '.join(clash) +
                                 '\n       Stop them first:  pkill -INT -f "ros2 launch|ros2 run" ; sleep 5'
                                 '\n       (or pass check_running:=false)'),
                     Shutdown(reason='Stage-1 nodes already running')]
            return acts
    return acts + launch_setup(context)


def launch_setup(context):
    pkg = get_package_share_directory('robot_base')
    cfg = os.path.join(pkg, 'config')
    use_ekf = _true(context, 'use_ekf')
    handheld = _arg(context, 'odom_mode') == 'handheld'
    if handheld:
        use_ekf = True          # keep the VO branch below; the EKF itself is skipped
    use_rtabmap = _true(context, 'use_rtabmap')
    part = _arg(context, 'part')
    if part not in ('all', 'base', 'slam'):
        raise RuntimeError(f'part:={part}: use all, base or slam')
    base, slam = part in ('all', 'base'), part in ('all', 'slam')
    t0 = T_VO if part == 'slam' else 0.0      # slam alone: VO at once, EKF / rtabmap 6 / 12 s later
    motors_enabled = _true(context, 'motors_enabled')
    cam_fps = _arg(context, 'cam_fps')
    depth_fps = _arg(context, 'depth_fps')
    cam_res = _arg(context, 'cam_res')
    depth_res = _arg(context, 'depth_res')
    vo_gpu = {'off': {}, 'gftt': {'GFTT/Gpu': 'true'},
              'gftt_orb': {'GFTT/Gpu': 'true', 'ORB/Gpu': 'true'},
              'flow': {'GFTT/Gpu': 'true', 'Vis/CorType': '1', 'Vis/CorFlowGpu': 'true'}}[_arg(context, 'vo_gpu')]
    rtabmap_gpu = {'GFTT/Gpu': 'true'} if _true(context, 'rtabmap_gpu') else {}

    with open(os.path.join(pkg, 'urdf', 'scout_robot.urdf')) as f:
        robot_description = f.read()

    acts = [LogInfo(msg=f'Stage 1 ({part})  ekf={use_ekf} rtabmap={use_rtabmap}  color {cam_res}@{cam_fps}  '
                        f'depth {depth_res}@{depth_fps}  MOTORS {("ARMED (operator release)" if _true(context, "require_release") else "ENABLED") if motors_enabled else "LOCKED"}')]

    if not base:
        return acts + slam_nodes(context, cfg, use_ekf, handheld, use_rtabmap, vo_gpu, rtabmap_gpu, t0)
    # 1. base controller -- script: ros2 run robot_base base_controller -p serial_port:=...
    acts.append(Node(
        package='robot_base', executable='base_controller', name='base_controller', output='screen',
        parameters=[{
            'serial_port': _arg(context, 'serial_port'),
            'track_width': float(_arg(context, 'track_width')),
            'motors_enabled': motors_enabled,
            'require_release': _true(context, 'require_release'),
            'publish_tf': not use_ekf,          # only one owner of odom->base_footprint (VO in handheld)
        }]))

    # 2. robot_state_publisher -- same URDF file as the script's rsp_params.yaml
    acts.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description}]))

    # 3. camera -- exactly the script's rs_launch.py arguments
    rs_launch = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
    acts.append(TimerAction(period=T_CAMERA, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch),
        launch_arguments={
            'camera_name': 'camera',
            'camera_namespace': 'camera',
            'align_depth.enable': 'true',
            'enable_gyro': 'true',
            'enable_accel': 'true',
            'unite_imu_method': '2',
            'rgb_camera.profile': f'{cam_res}x{cam_fps}',
            'depth_module.profile': f'{depth_res}x{depth_fps}',
            'config_file': os.path.join(cfg, 'realsense_l515.yaml'),   # global_time_enabled
            'initial_reset': _arg(context, 'cam_reset'),   # USB reset of the L515 first: after a cold boot it
                                                           # often streams colour but no depth until reset
        }.items())]))

    if use_ekf and not handheld and _true(context, 'gyro_bias'):
        # 4b. gyro bias remover: /camera/imu -> /camera/imu_unbiased (the EKF's yaw-rate input)
        # C++ port (scout_cpp, 5 Dec 2026): same topics and maths, ~1/5 of the CPU of the Python node.
        # Falls back to the Python node when scout_cpp is not built (or gyro_bias_cpp:=false).
        pkg = 'robot_base'
        if _true(context, 'gyro_bias_cpp'):
            try:
                get_package_share_directory('scout_cpp')
                pkg = 'scout_cpp'
            except Exception:  # noqa: BLE001  (PackageNotFoundError)
                acts.append(LogInfo(msg='scout_cpp not built: using the Python gyro_bias'))
        acts.append(TimerAction(period=T_CAMERA, actions=[Node(
            package=pkg, executable='gyro_bias', name='gyro_bias', output='screen')]))
    if slam:
        acts += slam_nodes(context, cfg, use_ekf, handheld, use_rtabmap, vo_gpu, rtabmap_gpu, t0)
    return acts


def slam_nodes(context, cfg, use_ekf, handheld, use_rtabmap, vo_gpu, rtabmap_gpu, t0):
    acts = []
    if use_ekf:
        # 4. visual odometry -- script: frame_id base_link, publish_tf false, approx_sync, queue 10
        acts.append(TimerAction(period=T_VO - t0, actions=[Node(
            package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry',
            output='log',   # one INFO line per frame: to ~/.ros/log, not the screen (costs ~1 Hz of VO)
            parameters=[{
                'frame_id': 'base_footprint' if handheld else 'base_link',
                'publish_tf': handheld,          # handheld: VO is the only odom source
                **({'Odom/ResetCountdown': '1'} if handheld else {}),   # recover by itself after "lost"
                'approx_sync': True,
                'sync_queue_size': 10,
                'Vis/MaxFeatures': _arg(context, 'vo_features'),
                'Odom/ImageDecimation': _arg(context, 'vo_decimation'),   # Task 7.2 step 5
                **vo_gpu,             # Task 7.2: see vo_gpu:= in the docstring
            }],
            remappings=[('rgb/image', RGB_TOPIC), ('depth/image', DEPTH_TOPIC),
                        ('rgb/camera_info', INFO_TOPIC),
                        ('odom', '/odometry/filtered' if handheld else '/vo')])]))

    if use_ekf and not handheld:
        # 5. EKF -- script: ekf_node --params-file ekf.yaml -r odometry/filtered:=/odometry/filtered
        acts.append(TimerAction(period=T_EKF - t0, actions=[Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
            parameters=[os.path.join(cfg, 'ekf.yaml'),
                        *([] if _true(context, 'gyro_bias') else [{'imu0': '/camera/imu'}])],
            remappings=[('odometry/filtered', '/odometry/filtered')])]))

    if use_rtabmap:
        # 6. rtabmap -- script parameters; odometry comes from TF (odom_frame_id), not a topic
        acts.append(TimerAction(period=T_RTABMAP - t0, actions=[Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
            arguments=['-d'] if _true(context, 'delete_db') else [],
            parameters=[{
                'frame_id': 'base_footprint',
                'odom_frame_id': 'odom',
                # map->odom at 10 Hz (default 20): every rclpy TF listener on the robot unpacks each /tf
                # message, and 8 Python nodes have one (4 Dec 2026 load work). map->odom changes slowly.
                'tf_delay': 0.1,
                # How much rtabmap trusts odometry between two map nodes. The default (0.001 = 3 cm / 1.8 deg)
                # is far tighter than Scout's EKF really is, so rtabmap threw away correct loop closures
                # ("wrong loop closure ... graph error ratio 3.3-9.8", 4 Dec 2026) and the drift stayed in the map.
                'odom_tf_linear_variance': float(_arg(context, 'odom_lin_var')),
                'odom_tf_angular_variance': float(_arg(context, 'odom_ang_var')),
                'subscribe_depth': True,
                'approx_sync': True,
                'sync_queue_size': 10,
                'Reg/Force3DoF': 'true',
                'Optimizer/Slam2D': 'true',
                'Mem/ImagePreDecimation': '2',
                'Kp/MaxFeatures': '400',
                # Grid: ground/obstacle split by HEIGHT (camera is level: 0.2 deg pitch from the accelerometer,
                # lens 0.2095 m up) instead of point normals. Floor = below 3 cm; obstacle = 3-23 cm.
                # Replay of the 3 Dec drive (with link refining): normals -> heights + ray tracing gave
                # obstacle cells 4010 -> 1869, free cells 1503 -> 3265, rtabmap time/node 1734 -> 819 ms.
                'Grid/NormalsSegmentation': 'false',
                'Grid/MaxGroundHeight': _arg(context, 'grid_ground'),
                'Grid/RangeMax': _arg(context, 'grid_range'),
                # Obstacles: anything from the floor up to 2 cm above the camera lens (0.2095 m) blocks
                # Scout; things higher up (table tops) are passed under. Same band as the Nav2 costmaps.
                'Grid/MaxObstacleHeight': '0.26',   # camera top + 2 cm (5 Dec 2026)
                'RGBD/LinearUpdate': '0.1',
                'RGBD/AngularUpdate': '0.1',
                # Re-measure each new node against the previous one with the camera (visual registration) and
                # use that instead of raw odometry when it succeeds. Replay of the 3 Dec drive: loop closures
                # accepted 22 -> 41, rejected 18 -> 0, ~22% fewer false obstacle cells, same time per node.
                'RGBD/NeighborLinkRefining': 'true' if _true(context, 'link_refining') else 'false',
                'Grid/3D': 'true' if _true(context, 'grid_3d') else 'false',
                'Grid/RayTracing': 'true' if _true(context, 'grid_raytracing') and not _true(context, 'grid_3d') else 'false',
                **rtabmap_gpu,
            }],
            remappings=[('rgb/image', RGB_TOPIC), ('depth/image', DEPTH_TOPIC),
                        ('rgb/camera_info', INFO_TOPIC)])]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('part', default_value='all',
                              description='all | base (base controller, robot model, camera) | slam (VO, EKF, rtabmap)'),
        DeclareLaunchArgument('use_rtabmap', default_value='true'),
        DeclareLaunchArgument('delete_db', default_value='true'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyTHS0'),
        DeclareLaunchArgument('track_width', default_value='0.32'),
        DeclareLaunchArgument('motors_enabled', default_value='false',
                              description='MOTOR LOCK: false = only v,0,0 is ever sent'),
        DeclareLaunchArgument('require_release', default_value='true',
                              description='true = even when motors_enabled, the wheels turn only while the operator '
                                          'has released motion (/motion/release from radio_link)'),
        DeclareLaunchArgument('cam_reset', default_value='false',
                              description='hardware-reset the L515 at start. Off by default: the reset itself can hang ("Resetting device..." and no images)'),
        DeclareLaunchArgument('cam_fps', default_value='15'),
        DeclareLaunchArgument('depth_fps', default_value='30'),
        # CPU test (4 Dec 2026): the driver aligns every depth frame to colour on the CPU (~70-85 % of a core).
        # Lower cam_res (aligned depth takes the colour size) and/or depth_fps:=15 cut that work.
        DeclareLaunchArgument('cam_res', default_value='640x480'),
        DeclareLaunchArgument('depth_res', default_value='640x480'),
        DeclareLaunchArgument('check_running', default_value='true'),
        DeclareLaunchArgument('vo_gpu', default_value='off'),
        DeclareLaunchArgument('rtabmap_gpu', default_value='false'),
        DeclareLaunchArgument('vo_decimation', default_value='2'),
        DeclareLaunchArgument('vo_features', default_value='600'),
        DeclareLaunchArgument('grid_3d', default_value='false',
                              description='true = 3-D local grids (web Height view); false = 2-D + ray tracing (cleaner map)'),
        DeclareLaunchArgument('grid_raytracing', default_value='true'),
        DeclareLaunchArgument('grid_ground', default_value='0.03', description='rtabmap Grid/MaxGroundHeight (m)'),
        DeclareLaunchArgument('grid_range', default_value='3.0', description='rtabmap Grid/RangeMax (m)'),
        DeclareLaunchArgument('gyro_bias_cpp', default_value='true',
                              description='true = the C++ gyro_bias from scout_cpp when it is built (else Python)'),
        DeclareLaunchArgument('gyro_bias', default_value='true',
                              description='true = EKF uses /camera/imu_unbiased from the gyro_bias node'),
        DeclareLaunchArgument('link_refining', default_value='true', description='rtabmap RGBD/NeighborLinkRefining'),
        DeclareLaunchArgument('odom_lin_var', default_value='0.01', description='rtabmap odom_tf_linear_variance (m^2)'),
        DeclareLaunchArgument('odom_ang_var', default_value='0.005', description='rtabmap odom_tf_angular_variance (rad^2)'),
        DeclareLaunchArgument('odom_mode', default_value='ekf', description='ekf | handheld (carried mapping)'),
        OpaqueFunction(function=preflight),
    ])
