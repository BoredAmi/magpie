"""Full simulation bringup for jgb_rover: Gazebo, ros2_control, IMU bias calibration, EKF,
visual floor scan, slam_toolbox, simulated MCP9808 + temperature heatmap, optional ArUco check,
path recorder and RViz.

  ros2 launch jgb_rover_bringup bringup_sim.launch.py world:=apartment camera_pitch:=0.26 \
      slam:=true rviz:=true inject_errors:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from jgb_rover_control.spec_params import render, to_measure_warnings
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def as_bool(context, name) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def world_is_apartment(context) -> bool:
    return LaunchConfiguration('world').perform(context) in ('apartment', 'apartment_slip')


def launch_setup(context):
    loc_share = get_package_share_directory('jgb_rover_localization')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('jgb_rover_gazebo'), 'launch', 'sim.launch.py')),
        launch_arguments={k: LaunchConfiguration(k) for k in
                          ('world', 'headless', 'headless_rendering', 'camera_pitch', 'inject_errors', 'arm', 'lidar', 'x', 'y', 'yaw')}.items())

    imu_bias = Node(
        package='jgb_rover_localization', executable='imu_bias_calibration', output='screen',
        parameters=[render(os.path.join(loc_share, 'config', 'imu_bias_calibration.yaml')),
                    {'use_sim_time': True}])

    ekf_overrides = {'use_sim_time': True}
    if as_bool(context, 'ekf_imu_accel'):
        ekf_overrides['imu0_config'] = [False, False, False, False, False, False,
                                        False, False, False, False, False, True,
                                        True, False, False]
    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
        parameters=[os.path.join(loc_share, 'config', 'ekf.yaml'), ekf_overrides])

    actions = [LogInfo(msg='WARNING ' + w) for w in to_measure_warnings()]
    actions += [sim, imu_bias, ekf]
    perception = LaunchConfiguration('perception').perform(context).lower()
    per_share = get_package_share_directory('jgb_rover_perception')
    if perception in ('depth', 'true'):
        # D435 depth image -> /visual_scan (as on the real robot)
        actions.append(Node(
            package='jgb_rover_perception', executable='depth_floor_scan', output='screen',
            parameters=[os.path.join(per_share, 'config', 'depth_floor_scan.yaml'), {'use_sim_time': True}]))
    elif perception == 'visual':
        # monocular floor-colour scan on the D435 colour image
        actions.append(Node(
            package='jgb_rover_perception', executable='visual_floor_scan', output='screen',
            parameters=[os.path.join(per_share, 'config', 'visual_floor_scan.yaml'), {'use_sim_time': True}]))
    lidar = LaunchConfiguration('lidar').perform(context)
    if lidar != 'none':
        actions.append(Node(
            package='jgb_rover_perception', executable='scan_self_filter', output='screen',
            parameters=[{'use_sim_time': True, 'model': lidar}]))
    spawn = [float(LaunchConfiguration(k).perform(context)) for k in ('x', 'y', 'yaw')]
    actions.append(Node(
        package='jgb_rover_bringup', executable='path_recorder.py', output='screen',
        parameters=[{'use_sim_time': True, 'spawn_pose': spawn}]))
    if as_bool(context, 'rviz'):
        actions.append(Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', os.path.join(get_package_share_directory('jgb_rover_bringup'), 'rviz', 'sim.rviz')],
            parameters=[{'use_sim_time': True}]))
    if as_bool(context, 'aruco'):
        per_share = get_package_share_directory('jgb_rover_perception')
        layout = os.path.join(get_package_share_directory('jgb_rover_gazebo'), 'config', 'apartment_layout.yaml')
        actions.append(Node(
            package='jgb_rover_perception', executable='aruco_detector', output='screen',
            parameters=[os.path.join(per_share, 'config', 'aruco_detector.yaml'),
                        {'use_sim_time': True, 'spawn_pose': spawn,
                         'ground_truth_file': layout if world_is_apartment(context) else ''}]))
    if as_bool(context, 'temperature'):
        tmp_share = get_package_share_directory('jgb_rover_temperature')
        layout = os.path.join(get_package_share_directory('jgb_rover_gazebo'), 'config', 'apartment_layout.yaml')
        actions.append(Node(
            package='jgb_rover_temperature', executable='sim_mcp9808', output='screen',
            parameters=[render(os.path.join(tmp_share, 'config', 'mcp9808_driver.yaml')),
                        {'use_sim_time': True, 'layout_file': layout if world_is_apartment(context) else ''}]))
        actions.append(Node(
            package='jgb_rover_temperature', executable='temperature_mapper', output='screen',
            parameters=[render(os.path.join(tmp_share, 'config', 'temperature_mapper.yaml')),
                        {'use_sim_time': True, 'map_topic': '/map' if as_bool(context, 'slam') else ''}]))
    if as_bool(context, 'slam'):
        slam_params = LaunchConfiguration('slam_params_file').perform(context) or os.path.join(
            get_package_share_directory('jgb_rover_bringup'), 'config', 'slam_toolbox.yaml')
        source = LaunchConfiguration('slam_source').perform(context)
        use_lidar = source == 'lidar' or (source == 'auto' and lidar != 'none')
        files = [slam_params] + ([os.path.join(get_package_share_directory('jgb_rover_bringup'), 'config',
                                               'slam_toolbox_lidar.yaml')] if use_lidar else [])
        matching = LaunchConfiguration('slam_scan_matching').perform(context)
        actions.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
            parameters=[*files, {'use_sim_time': True,
                                 'use_scan_matching': use_lidar if matching == 'auto' else matching == 'true'}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='apartment',
                              description='apartment | apartment_slip | path to .sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('headless_rendering', default_value='false',
                              description='EGL rendering for machines without a display'),
        DeclareLaunchArgument('camera_pitch', default_value='',
                              description='rad down; empty = robot_spec.yaml (0, level D435)'),
        DeclareLaunchArgument('inject_errors', default_value='false',
                              description='left wheel 1.5 % smaller (sim_assumptions.yaml)'),
        DeclareLaunchArgument('ekf_imu_accel', default_value='false',
                              description='also fuse IMU forward acceleration in the EKF'),
        DeclareLaunchArgument('perception', default_value='depth',
                              description='depth (D435 depth -> /visual_scan) | visual (colour floor scan) | none'),
        DeclareLaunchArgument('lidar', default_value='rplidar_c1', description='none | ld19 | rplidar_c1 | rplidar_a1 (robot_spec.yaml lidar.models; /scan)'),
        DeclareLaunchArgument('arm', default_value='true', description='SO-101 arm + controllers'),
        DeclareLaunchArgument('slam', default_value='true', description='slam_toolbox'),
        DeclareLaunchArgument('slam_source', default_value='auto',
                              description='auto (lidar if there is one, else camera) | lidar (/scan) | camera (/visual_scan)'),
        DeclareLaunchArgument('slam_params_file', default_value='',
                              description='slam_toolbox params; empty = jgb_rover_bringup/config/slam_toolbox.yaml'),
        DeclareLaunchArgument('slam_scan_matching', default_value='auto',
                              description='auto: on with the lidar, off with the camera scan (see README) | true | false'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz with map, scan, paths, debug image'),
        DeclareLaunchArgument('temperature', default_value='false',
                              description='simulated MCP9808 + temperature heatmap (/temperature_map); '
                                          'off by default: the sensor is not fitted on the robot for now'),
        DeclareLaunchArgument('aruco', default_value='false', description='ArUco landmark detector + map check'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        SetEnvironmentVariable('PYTHONNOUSERSITE', '1'),
        OpaqueFunction(function=launch_setup),
    ])
