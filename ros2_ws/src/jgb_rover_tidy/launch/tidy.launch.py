"""Everything above the bringup: Nav2, object detector and memory, tray marker, pick and place, behaviour tree.

  ros2 launch jgb_rover_bringup bringup_sim.launch.py camera_pitch:=0.436
  ros2 launch jgb_rover_tidy tidy.launch.py camera_pitch:=0.436

start:=false leaves out the behaviour tree; pick_object and place_object can then be called by hand.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from jgb_rover_control.spec_params import load_spec
from jgb_rover_navigation.footprint import footprint_polygon


def setup(context):
    arg = context.launch_configurations
    share = get_package_share_directory('jgb_rover_tidy')
    sim = {'use_sim_time': arg['use_sim_time'].lower() == 'true'}
    params = [arg['params_file'] or os.path.join(share, 'config', 'tidy.yaml'), sim]
    outline = [float(v) for p in footprint_polygon(load_spec()) for v in p]

    def include(package, name, **args):
        path = os.path.join(get_package_share_directory(package), 'launch', name)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())
    actions = []
    if arg['navigation'].lower() == 'true':
        actions.append(include('jgb_rover_navigation', 'navigation.launch.py', use_sim_time=arg['use_sim_time']))
    actions += [
        include('jgb_rover_objects', 'objects.launch.py', use_sim_time=arg['use_sim_time'],
                segmenter=arg['segmenter'],
                depth_topic=arg['depth_topic'], camera_info_topic=arg['camera_info_topic']),
        Node(package='jgb_rover_perception', executable='aruco_detector', name='tray_marker_detector',
             output='screen', parameters=params),
        Node(package='jgb_rover_tasks', executable='manipulation_server', output='screen',
             parameters=[sim, {'camera_pitch': arg['camera_pitch']}])]
    if arg['start'].lower() == 'true':
        actions.append(Node(package='jgb_rover_tidy', executable='tidy_up', output='screen',
                            parameters=[*params, {'footprint': outline,
                                                  'tree': os.path.join(share, 'trees', 'tidy.xml')}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='false on the real robot'),
        DeclareLaunchArgument('camera_pitch', default_value='', description='rad; as given to the bringup'),
        DeclareLaunchArgument('navigation', default_value='true', description='also start Nav2'),
        DeclareLaunchArgument('start', default_value='true', description='start tidying'),
        DeclareLaunchArgument('params_file', default_value='', description='empty = config/tidy.yaml'),
        DeclareLaunchArgument('segmenter', default_value='depth_cluster', description='depth_cluster | learned'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_rect_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/depth/camera_info'),
        SetEnvironmentVariable('PYTHONNOUSERSITE', '1'),
        OpaqueFunction(function=setup),
    ])
