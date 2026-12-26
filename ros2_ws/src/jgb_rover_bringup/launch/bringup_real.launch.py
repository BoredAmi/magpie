"""Bringup for the REAL arm_rover: ESP32 DevKit board (wheels, optional MPU6050) over USB-UART at 921600 baud through ros2_control,
IMU bias calibration, EKF, and optionally the RealSense D435 (under the deck front), the depth floor
scan, the RPLIDAR C1 (rear seat) and slam_toolbox. The SO-101 is off by default (arm_driver:=none, joints published at the stowed pose).
The same nodes and topics as bringup_sim.launch.py, with wall-clock time. No temperature sensor (not fitted for now).

  ros2 launch jgb_rover_bringup bringup_real.launch.py                      # everything
  ros2 launch jgb_rover_bringup bringup_real.launch.py camera:=false        # drive + odometry only
  ros2 launch jgb_rover_bringup bringup_real.launch.py serial_port:=/dev/ttyUSB0
  ros2 launch jgb_rover_bringup bringup_real.launch.py lidar:=none          # without the lidar
  ros2 launch jgb_rover_bringup bringup_real.launch.py slow:=true             # walking pace
  ros2 launch jgb_rover_bringup bringup_real.launch.py arm_driver:=read_only   # arm joints measured, motors untouched
  ros2 launch jgb_rover_bringup bringup_real.launch.py arm_driver:=on          # arm holds its pose and takes commands

Keep the robot still for the first 3 s (gyro bias calibration).
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
import yaml
from jgb_rover_bringup.so101_params import so101_params
from jgb_rover_control.spec_params import load_spec, render, to_measure_warnings, wall_clock
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def as_bool(context, name) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def with_slow_limits(param_path: str) -> str:
    """diff_drive_controller velocity / acceleration limits from robot_spec.yaml drive.slow_limits."""
    lim = load_spec()['drive']['slow_limits']
    with open(param_path) as f:
        data = yaml.safe_load(f)
    p = data['diff_drive_controller']['ros__parameters']
    for axis, vel, acc in (('linear.x', 'linear', 'linear_accel'), ('angular.z', 'angular', 'angular_accel')):
        p[f'{axis}.max_velocity'], p[f'{axis}.min_velocity'] = lim[vel], -lim[vel]
        p[f'{axis}.max_acceleration'], p[f'{axis}.min_acceleration'] = lim[acc], -lim[acc]
    out = os.path.join(os.path.dirname(param_path), 'slow_' + os.path.basename(param_path))
    with open(out, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return out


def launch_setup(context):
    desc_share = get_package_share_directory('jgb_rover_description')
    ctrl_share = get_package_share_directory('jgb_rover_control')
    loc_share = get_package_share_directory('jgb_rover_localization')
    wall = {'use_sim_time': False}
    # IMU: the D435i's own IMU (default) or the MPU6050 on the Teensy board (imu_source:=mpu6050)
    d435i_imu = LaunchConfiguration('imu_source').perform(context) == 'd435i'
    imu_spec = load_spec()['imu']

    # RPLIDAR C1: skipped with a warning when its serial port is missing (not mounted / not plugged in)
    lidar = LaunchConfiguration('lidar').perform(context)
    lidar_spec = load_spec()['lidar']
    lidar_port = LaunchConfiguration('lidar_port').perform(context) or lidar_spec['driver']['serial_port']
    lidar_warning = []
    if lidar not in ('none', 'rplidar_c1'):
        raise RuntimeError(f'lidar:={lidar}: only rplidar_c1 has a driver on the real robot')
    if lidar != 'none' and not os.path.exists(lidar_port):
        lidar_warning = [LogInfo(msg=f'WARNING lidar: {lidar_port} not found, starting without the lidar '
                                     '(plugged in? udev rule installed? see QUICKSTART_REAL_ROBOT.md)')]
        lidar = 'none'

    # real arm: read_only = measured joints, torque untouched; on = holds its pose, arm + gripper controllers
    arm_driver = LaunchConfiguration('arm_driver').perform(context)
    if arm_driver not in ('none', 'read_only', 'on'):
        raise RuntimeError(f'arm_driver:={arm_driver}: use none, read_only or on')
    if not as_bool(context, 'arm'):
        arm_driver = 'none'
    arm_file = ''
    if arm_driver != 'none':
        with open(os.path.join(desc_share, 'config', 'real_hardware.yaml')) as f:
            arm_hw = yaml.safe_load(f)['arm']
        params = so101_params(
            LaunchConfiguration('arm_calibration').perform(context) or arm_hw['calibration'],
            os.path.join(desc_share, 'third_party', 'so101', 'so101_new_calib.urdf'), load_spec(), arm_hw,
            LaunchConfiguration('arm_port').perform(context), arm_driver == 'on')
        arm_file = os.path.join(tempfile.mkdtemp(prefix='jgb_rover_arm_'), 'so101.yaml')
        with open(arm_file, 'w') as f:
            yaml.safe_dump(params, f)

    robot_description = ParameterValue(Command(
        ['xacro ', os.path.join(desc_share, 'urdf', 'jgb_rover.urdf.xacro'),
         ' sim_gazebo:=false',
         ' arm:=', LaunchConfiguration('arm'),
         ' lidar:=', lidar,
         ' camera_pitch:=', LaunchConfiguration('camera_pitch'),
         ' arm_hardware_file:=', arm_file,
         ' serial_port:=', LaunchConfiguration('serial_port')]),
        value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description}, wall])

    # The parameter files are shared with the simulation and set use_sim_time: true per node, which
    # beats a {'use_sim_time': False} dict (that one is a '/**' wildcard): wall_clock() rewrites them.
    # controllers_real.yaml adds the IMU broadcaster (later files override earlier ones).
    controllers = wall_clock(render(os.path.join(ctrl_share, 'config', 'controllers.yaml')))
    if as_bool(context, 'slow'):
        controllers = with_slow_limits(controllers)
    control_node = Node(
        package='controller_manager', executable='ros2_control_node', output='screen',
        parameters=[{'robot_description': robot_description}, controllers,
                    os.path.join(ctrl_share, 'config', 'controllers_real.yaml')],
        remappings=[('/diff_drive_controller/cmd_vel', '/cmd_vel'),
                    ('/diff_drive_controller/odom', '/wheel/odom'),
                    ('/imu_sensor_broadcaster/imu', '/imu/data_raw')])

    spawners = [
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=[name, '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '30'])
        for name in ('joint_state_broadcaster', 'diff_drive_controller')
        + (('imu_sensor_broadcaster',) if not d435i_imu else ())
        + (('arm_controller', 'gripper_controller') if arm_driver == 'on' else ())]

    imu_bias = Node(
        package='jgb_rover_localization', executable='imu_bias_calibration', output='screen',
        parameters=[render(os.path.join(loc_share, 'config', 'imu_bias_calibration.yaml')), wall,
                    {'imu_in': '/camera/imu'} if d435i_imu else {}])

    ekf_overrides = dict(wall)
    if as_bool(context, 'ekf_imu_accel'):
        ekf_overrides['imu0_config'] = [False, False, False, False, False, False,
                                        False, False, False, False, False, True,
                                        True, False, False]
    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
        parameters=[wall_clock(os.path.join(loc_share, 'config', 'ekf.yaml')), ekf_overrides])

    actions = [LogInfo(msg='WARNING ' + w) for w in to_measure_warnings()]
    actions += lidar_warning + [rsp, control_node, *spawners, imu_bias, ekf]
    if as_bool(context, 'arm') and arm_driver == 'none':
        actions.append(Node(package='jgb_rover_bringup', executable='arm_stowed_state.py', output='screen',
                            parameters=[wall]))

    if lidar != 'none':
        # Slamtec's driver publishes 'scan'; scan_self_filter turns /scan_raw into /scan
        actions.append(Node(
            package='sllidar_ros2', executable='sllidar_node', name='sllidar_node', output='screen',
            parameters=[{'channel_type': 'serial', 'serial_port': lidar_port,
                         'serial_baudrate': int(lidar_spec['driver']['baud']), 'frame_id': lidar_spec['frame'],
                         'inverted': False, 'angle_compensate': True,
                         'scan_mode': lidar_spec['driver']['scan_mode']}],
            remappings=[('scan', lidar_spec['raw_topic'])]))
        actions.append(Node(
            package='jgb_rover_perception', executable='scan_self_filter', output='screen',
            parameters=[wall, {'model': lidar}]))

    camera = as_bool(context, 'camera')
    if camera or d435i_imu:
        # realsense2_camera (apt: ros-humble-realsense2-camera) publishes camera_depth_frame ... below
        # camera_link, which the URDF places under the deck front. camera_namespace '' keeps the topics at
        # /camera/depth/... (as in the simulation); newer drivers default to /camera/camera/...
        rs_launch = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            launch_arguments={
                'camera_name': 'camera', 'camera_namespace': '',
                'enable_depth': 'true' if camera else 'false',
                'enable_color': LaunchConfiguration('d435_color') if camera else 'false',
                'enable_infra1': 'false', 'enable_infra2': 'false',
                # D435i IMU -> /camera/imu (sensor_msgs/Imu, gyro + accel united at the gyro rate,
                # frame camera_imu_optical_frame); imu_bias_calibration reads it instead of /imu/data_raw
                'enable_gyro': 'true' if d435i_imu else 'false',
                'enable_accel': 'true' if d435i_imu else 'false',
                'gyro_fps': str(int(imu_spec['rate_hz'])), 'accel_fps': str(int(imu_spec['accel_rate_hz'])),
                'unite_imu_method': '2',      # 2 = linear interpolation (realsense2_camera 4.5x)
                'pointcloud.enable': 'false', 
                # depth lined up with the colour picture, for jgb_rover_objects (needs d435_color:=true)
                'align_depth.enable': LaunchConfiguration('d435_color'),
                'depth_module.profile': LaunchConfiguration('d435_depth_profile'),
                'rgb_camera.profile': LaunchConfiguration('d435_color_profile'),
                'initial_reset': 'true',      # a D435 left in a bad state by a killed process
            }.items()))
    if camera and as_bool(context, 'perception'):
        per_share = get_package_share_directory('jgb_rover_perception')
        actions.append(Node(
            package='jgb_rover_perception', executable='depth_floor_scan', output='screen',
            parameters=[os.path.join(per_share, 'config', 'depth_floor_scan.yaml'), wall]))
        if as_bool(context, 'aruco') and as_bool(context, 'd435_color'):
            actions.append(Node(
                package='jgb_rover_perception', executable='aruco_detector', output='screen',
                parameters=[os.path.join(per_share, 'config', 'aruco_detector.yaml'),
                            {'use_sim_time': False, 'ground_truth_file': ''}]))
    source = LaunchConfiguration('slam_source').perform(context)
    use_lidar = lidar != 'none' and source in ('auto', 'lidar')
    if as_bool(context, 'slam') and (use_lidar or (camera and as_bool(context, 'perception'))):
        cfg = os.path.join(get_package_share_directory('jgb_rover_bringup'), 'config')
        files = [wall_clock(LaunchConfiguration('slam_params_file').perform(context)
                            or os.path.join(cfg, 'slam_toolbox.yaml'))]
        if use_lidar:
            files.append(os.path.join(cfg, 'slam_toolbox_lidar.yaml'))
        matching = LaunchConfiguration('slam_scan_matching').perform(context)
        actions.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
            parameters=[*files, {'use_sim_time': False,
                                 'use_scan_matching': use_lidar if matching == 'auto' else matching == 'true'}]))
    if as_bool(context, 'rviz'):
        actions.append(Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', os.path.join(get_package_share_directory('jgb_rover_bringup'), 'rviz', 'sim.rviz')],
            parameters=[wall]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='',
                              description='MCU board serial port; empty = real_hardware.yaml (/dev/jgb_rover_mcu, '
                                          'falls back to /dev/ttyUSB0)'),
        DeclareLaunchArgument('lidar', default_value='rplidar_c1', description='rplidar_c1 | none'),
        DeclareLaunchArgument('lidar_port', default_value='', description='empty = robot_spec.yaml (/dev/rplidar)'),
        DeclareLaunchArgument('camera', default_value='true', description='D435 + depth floor scan'),
        DeclareLaunchArgument('imu_source', default_value='d435i',
                              description='d435i (camera IMU, /camera/imu) | mpu6050 (optional GY-521 on the ESP32, /imu/data_raw)'),
        DeclareLaunchArgument('d435_depth_profile', default_value='640x480x15', description='WxHxFPS'),
        DeclareLaunchArgument('d435_color', default_value='false', description='D435 colour stream (ArUco needs it)'),
        DeclareLaunchArgument('d435_color_profile', default_value='640x480x15'),
        DeclareLaunchArgument('camera_pitch', default_value='',
                              description='rad down; empty = robot_spec.yaml camera_d435 (0, level)'),
        DeclareLaunchArgument('arm', default_value='true',
                              description='SO-101 in the URDF'),
        DeclareLaunchArgument('arm_driver', default_value='none',
                              description='none (joints published at the stowed pose) | read_only (measured, torque '
                                          'untouched) | on (holds its pose, arm_controller + gripper_controller)'),
        DeclareLaunchArgument('arm_port', default_value='', description='empty = real_hardware.yaml (/dev/ttyACM0)'),
        DeclareLaunchArgument('arm_calibration', default_value='',
                              description='LeRobot calibration json; empty = real_hardware.yaml'),
        DeclareLaunchArgument('perception', default_value='true', description='depth floor scan -> /visual_scan (needs camera)'),
        DeclareLaunchArgument('slam', default_value='true', description='slam_toolbox'),
        DeclareLaunchArgument('slam_source', default_value='auto',
                              description='auto (lidar if there is one, else camera) | lidar (/scan) | camera (/visual_scan)'),
        DeclareLaunchArgument('slam_params_file', default_value=''),
        DeclareLaunchArgument('slam_scan_matching', default_value='auto',
                              description='auto: on with the lidar, off with the camera scan (see README) | true | false'),
        DeclareLaunchArgument('aruco', default_value='false', description='ArUco landmark detector (needs d435_color:=true)'),
        DeclareLaunchArgument('ekf_imu_accel', default_value='false'),
        DeclareLaunchArgument('slow', default_value='false',
                              description='robot_spec.yaml drive.slow_limits instead of suggested_limits'),
        DeclareLaunchArgument('rviz', default_value='false', description='RViz (off: the Pi has no display)'),
        SetEnvironmentVariable('PYTHONNOUSERSITE', '1'),
        OpaqueFunction(function=launch_setup),
    ])
