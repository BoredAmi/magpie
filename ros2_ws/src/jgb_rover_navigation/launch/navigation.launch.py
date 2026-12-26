"""Nav2 for arm_rover. Start it next to a running bringup (which provides /map, TF, /scan and /visual_scan):

  ros2 launch jgb_rover_bringup bringup_sim.launch.py
  ros2 launch jgb_rover_navigation navigation.launch.py                        # simulation
  ros2 launch jgb_rover_navigation navigation.launch.py use_sim_time:=false max_speed:=0.10    # real robot, first run

Speed commands: controller / behaviors -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> cmd_vel_gate
-> /cmd_vel. The gate only lets the robot drive while the arm is stowed. On the real robot that needs
arm_driver:=read_only or on: with the default arm_stowed_state.py always reports 'stowed'.
"""
import json
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from jgb_rover_control.spec_params import load_spec, render, wall_clock
from jgb_rover_navigation.footprint import as_nav2_string, footprint_polygon
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node

LIFECYCLE = {'controller_server': 'nav2_controller', 'planner_server': 'nav2_planner',
             'behavior_server': 'nav2_behaviors', 'bt_navigator': 'nav2_bt_navigator',
             'velocity_smoother': 'nav2_velocity_smoother'}


def params_file(sim: bool, max_speed: float) -> str:
    rendered = render(os.path.join(get_package_share_directory('jgb_rover_navigation'), 'config', 'nav2.yaml'))
    text = open(rendered).read().replace('FOOTPRINT', as_nav2_string(footprint_polygon(load_spec())))
    out = os.path.join(tempfile.mkdtemp(prefix='jgb_rover_nav_'), 'nav2.yaml')
    # ROS parameter files do not support YAML anchors: write them out in full
    data = json.loads(json.dumps(yaml.safe_load(text)))
    follow = data['controller_server']['ros__parameters']['FollowPath']
    follow['desired_linear_vel'] = min(max_speed, follow['desired_linear_vel'])
    smoother = data['velocity_smoother']['ros__parameters']
    smoother['max_velocity'][0] = min(max_speed, smoother['max_velocity'][0])
    smoother['min_velocity'][0] = max(-max_speed, smoother['min_velocity'][0])
    with open(out, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return out if sim else wall_clock(out)


def setup(context):
    sim = context.launch_configurations['use_sim_time'].lower() == 'true'
    params = params_file(sim, float(context.launch_configurations['max_speed']))
    remaps = {'controller_server': [('cmd_vel', 'cmd_vel_nav')], 'behavior_server': [('cmd_vel', 'cmd_vel_nav')],
              'velocity_smoother': [('cmd_vel', 'cmd_vel_nav')]}
    nodes = [Node(package=pkg, executable=name, name=name, output='screen', parameters=[params],
                  remappings=remaps.get(name, [])) for name, pkg in LIFECYCLE.items()]
    nodes.append(Node(package='jgb_rover_navigation', executable='cmd_vel_gate', output='screen',
                      parameters=[{'use_sim_time': sim,
                                   'require_stowed': context.launch_configurations['require_stowed'] == 'true'}]))
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', output='screen',
                      parameters=[{'use_sim_time': sim, 'autostart': True, 'node_names': list(LIFECYCLE)}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='false on the real robot'),
        DeclareLaunchArgument('max_speed', default_value='0.25', description='m/s; lower it for first runs, never above 0.25'),
        DeclareLaunchArgument('require_stowed', default_value='true',
                              description='only drive while the arm is in the stowed or carrying pose'),
        SetEnvironmentVariable('PYTHONNOUSERSITE', '1'),
        OpaqueFunction(function=setup),
    ])
