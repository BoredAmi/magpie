"""MoveIt 2 move_group for the SO-101 on arm_rover. Start it next to a running bringup:

  ros2 launch jgb_rover_bringup bringup_sim.launch.py            # Gazebo + arm_controller + gripper_controller
  ros2 launch jgb_rover_moveit_config move_group.launch.py        # planning + execution
  ros2 launch jgb_rover_moveit_config move_group.launch.py rviz:=true

MoveIt plans with its own copy of the URDF in which the D435 + bracket collision box is inflated by
robot_spec.yaml arm_so101.planning.camera_box_padding (xacro arg planning_padding:=true); Gazebo and
robot_state_publisher keep the plain box. Velocity / acceleration limits come from the same spec section.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def moveit_config(padding=True, camera_pitch=''):
    desc = get_package_share_directory('jgb_rover_description')
    spec = yaml.safe_load(open(os.path.join(desc, 'config', 'robot_spec.yaml')))
    plan = spec['arm_so101']['planning']
    cfg = (MoveItConfigsBuilder('arm_rover', package_name='jgb_rover_moveit_config')
           .robot_description(file_path=os.path.join(desc, 'urdf', 'jgb_rover.urdf.xacro'),
                              mappings={'planning_padding': 'true' if padding else 'false', 'arm': 'true',
                                        'camera_pitch': camera_pitch})
           .robot_description_semantic(file_path='config/arm_rover.srdf.xacro')
           .robot_description_kinematics(file_path='config/kinematics.yaml')
           .trajectory_execution(file_path='config/moveit_controllers.yaml')
           .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
           .to_moveit_configs())
    arm = ['arm_' + j for j in spec['arm_so101']['joints']]
    cfg.joint_limits = {'robot_description_planning': {
        'default_velocity_scaling_factor': plan['max_velocity_scaling'],
        'default_acceleration_scaling_factor': 1.0,
        'joint_limits': {j: {'has_velocity_limits': True, 'max_velocity': plan['max_velocity'],
                             'has_acceleration_limits': True, 'max_acceleration': plan['max_acceleration']}
                         for j in arm}}}
    return cfg


def setup(context):
    use_sim_time = context.launch_configurations['use_sim_time'] == 'true'
    cfg = moveit_config(padding=True, camera_pitch=context.launch_configurations['camera_pitch'])
    # move_group reads robot_description as a parameter (the padded model), not the /robot_description topic
    params = [cfg.to_dict(), {'use_sim_time': use_sim_time}]
    actions = [Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=params)]
    if context.launch_configurations['rviz'] == 'true':
        rviz_cfg = os.path.join(get_package_share_directory('moveit_configs_utils'), 'default_configs', 'moveit.rviz')
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', rviz_cfg] if os.path.exists(rviz_cfg) else [],
                            parameters=[cfg.robot_description, cfg.robot_description_semantic,
                                        cfg.robot_description_kinematics, cfg.planning_pipelines,
                                        {'use_sim_time': use_sim_time}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='false on the real robot'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('camera_pitch', default_value='',
                              description='D435 pitch down [rad], same as the bringup; empty = robot_spec.yaml'),
        OpaqueFunction(function=setup),
    ])
