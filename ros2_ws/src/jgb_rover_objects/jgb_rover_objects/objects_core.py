"""The simulated small objects: sizes, colours and SDF text, no ROS imports.

The SDF files are in models/<class>/model.sdf; the sizes here must match them (test_objects_core.py checks it).
Model names in the simulator are obj_<number>_<class>_<colour>, so that class and colour can be read back.
"""
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

COLOURS = {'red': (0.80, 0.10, 0.10), 'blue': (0.10, 0.20, 0.80), 'green': (0.10, 0.60, 0.20),
           'yellow': (0.90, 0.75, 0.10), 'orange': (0.90, 0.40, 0.05), 'white': (0.90, 0.90, 0.90),
           'black': (0.08, 0.08, 0.08)}


@dataclass(frozen=True)
class ObjectClass:
    name: str
    kind: str                # box | cylinder (axis along x) | sphere
    size: tuple              # m, along x, y, z of the model frame
    category_id: int
    yaw_period: float        # rad after which the object looks the same; 0 = yaw has no meaning

    @property
    def radius(self) -> float:
        """Radius of the floor area it covers."""
        return 0.5 * (self.size[0] if self.kind == 'sphere' else float(np.hypot(*self.size[:2])))


CLASSES = {c.name: c for c in (
    ObjectClass('toy_block', 'box', (0.03, 0.03, 0.03), 1, np.pi / 2),
    ObjectClass('marker_pen', 'cylinder', (0.12, 0.018, 0.018), 2, np.pi),
    ObjectClass('ball', 'sphere', (0.04, 0.04, 0.04), 3, 0.0))}


@dataclass
class ObjectPose:
    cls: ObjectClass
    colour: str
    position: np.ndarray     # (3,) centre
    R: np.ndarray            # (3, 3)
    name: str = ''

    @property
    def yaw(self) -> float:
        return float(np.arctan2(self.R[1, 0], self.R[0, 0]))


def object_name(number: int, cls: str, colour: str) -> str:
    return f'obj_{number}_{cls}_{colour}'


def parse_name(name: str):
    """obj_3_toy_block_red -> (CLASSES['toy_block'], 'red'); None for any other model."""
    parts = name.split('_')
    if len(parts) < 4 or parts[0] != 'obj' or '_'.join(parts[2:-1]) not in CLASSES:
        return None
    return CLASSES['_'.join(parts[2:-1])], parts[-1]


def model_sdf(models_dir, cls: str, colour: str, name: str) -> str:
    """The model file with its name and colour replaced."""
    root = ET.parse(Path(models_dir) / cls / 'model.sdf').getroot()
    root.find('model').set('name', name)
    rgb = ' '.join(str(c) for c in COLOURS[colour])
    for tag in ('ambient', 'diffuse'):
        for el in root.iter(tag):
            el.text = f'{rgb} 1'
    return ET.tostring(root, encoding='unicode')
