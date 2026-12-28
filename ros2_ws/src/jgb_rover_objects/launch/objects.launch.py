"""Object detector and object memory, for the simulation or the robot.

  ros2 launch jgb_rover_objects objects.launch.py                       # simulation
  ros2 launch jgb_rover_objects objects.launch.py use_sim_time:=false \
      depth_topic:=/camera/aligned_depth_to_color/image_raw camera_info_topic:=/camera/color/camera_info
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = [os.path.join(get_package_share_directory('jgb_rover_objects'), 'config', 'objects.yaml'),
              {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
               'segmenter': LaunchConfiguration('segmenter'),
               'depth_topic': LaunchConfiguration('depth_topic'),
               'camera_info_topic': LaunchConfiguration('camera_info_topic')}]
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('segmenter', default_value='depth_cluster', description='depth_cluster | learned'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_rect_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/depth/camera_info'),
        DeclareLaunchArgument('memory', default_value='true', description='needs the map frame (SLAM)'),
        SetEnvironmentVariable('PYTHONNOUSERSITE', '1'),
        Node(package='jgb_rover_objects', executable='object_detector', output='screen', parameters=params),
        Node(package='jgb_rover_objects', executable='object_memory', output='screen', parameters=params,
             condition=IfCondition(LaunchConfiguration('memory'))),
    ])
