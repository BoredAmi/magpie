"""Remove lidar returns from the robot itself (battery, deck legs, wires). No ROS imports."""
import numpy as np


def filter_self_hits(ranges, angle_min, angle_increment, pose, box):
    """Copy of ranges with every hit inside the robot's box set to NaN.

    pose: (x, y, yaw) of the lidar in base_footprint; box: {'x': [min, max], 'y': [min, max]} there.
    NaN and not inf: inf means "nothing there" and would clear map cells behind the robot's own body.
    """
    r = np.array(ranges, dtype=np.float32)
    a = pose[2] + angle_min + angle_increment * np.arange(len(r))
    with np.errstate(invalid='ignore'):
        x = pose[0] + r * np.cos(a)
        y = pose[1] + r * np.sin(a)
        inside = (x > box['x'][0]) & (x < box['x'][1]) & (y > box['y'][0]) & (y < box['y'][1])
    r[inside & np.isfinite(r)] = np.nan
    return r
