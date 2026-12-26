"""Hardware parameters of the real SO-101 for ros2_control (jgb_rover_hardware/So101System), collected from:
the LeRobot calibration file (ticks), the arm URDF (joint limits), robot_spec.yaml (rest pose, speed limit) and
real_hardware.yaml (port, torque). No ROS imports.
"""
import json
import os
import xml.etree.ElementTree as ET


def so101_params(calibration_path: str, arm_urdf_path: str, spec: dict, arm_hw: dict, port: str = '',
                 enable_torque: bool = False) -> dict:
    path = os.path.expanduser(calibration_path)
    if not os.path.exists(path):
        raise FileNotFoundError(f'arm calibration {path} not found: run lerobot-calibrate, or set arm_calibration:=')
    with open(path) as f:
        calibration = json.load(f)
    limits = {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
              for j in ET.parse(arm_urdf_path).getroot().findall('joint') if j.find('limit') is not None}
    arm = spec['arm_so101']
    missing = [j for j in arm['joints'] if j not in calibration]
    if missing:
        raise ValueError(f'{path} has no calibration for {missing}')
    joints = {}
    for name in arm['joints']:
        cal, (lower, upper) = calibration[name], limits[name]
        if cal.get('drive_mode', 0) != 0:
            raise ValueError(f'{name}: drive_mode {cal["drive_mode"]} is not supported')
        gripper = name == 'gripper'
        joints[name] = {
            'id': cal['id'], 'range_min': cal['range_min'], 'range_max': cal['range_max'],
            'homing_offset': cal['homing_offset'], 'lower': lower, 'upper': upper, 'map_range_to_limits': gripper,
            'torque_limit': arm_hw['gripper_torque_limit'] if gripper else arm_hw['torque_limit'],
            'rest': arm['poses']['stowed'][name]}
    return {'serial_port': port or arm_hw['serial_port'], 'baud_rate': arm_hw['baud_rate'],
            'max_velocity': arm['planning']['max_velocity'] * arm['planning']['max_velocity_scaling'],
            'enable_torque': enable_torque, 'joints': joints}
