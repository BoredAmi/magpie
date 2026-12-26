"""Robot outline for Nav2, built from robot_spec.yaml (no ROS imports)."""


def footprint_polygon(spec: dict) -> list:
    """Convex outline [(x, y), ...] in base_footprint: camera front, body, wheels, lidar seat."""
    fp, drive = spec['footprint'], spec['drive']
    cam_half = spec['camera_d435']['body']['size'][1] / 2
    seat_half = spec['lidar']['seat_collision']['box'][1] / 2
    half_len = max(fp['body_length_x'] / 2, spec['casters']['front_swivel_axis_xy'][0])
    half_body = fp['body_width_y'] / 2
    wheel_x, wheel_y = drive['wheel_radius'], fp['overall_width_incl_wheels'] / 2
    left = [(fp['front_x'], cam_half), (half_len, half_body), (wheel_x, wheel_y),
            (-wheel_x, wheel_y), (-half_len, half_body), (fp['rear_x'], seat_half)]
    return left + [(x, -y) for x, y in reversed(left)]


def as_nav2_string(polygon) -> str:
    return '[' + ', '.join(f'[{x:.4f}, {y:.4f}]' for x, y in polygon) + ']'
