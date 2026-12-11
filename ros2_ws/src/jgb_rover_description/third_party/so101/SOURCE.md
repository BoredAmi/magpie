# SO-101 arm model (vendored)

- Source: https://github.com/TheRobotStudio/SO-ARM100, folder `Simulation/SO101`
- Commit: `141aea7bcac2744d92998e30268c413202a56f96`
- Files: `so101_new_calib.urdf` unchanged; `assets/` holds only the STL meshes that URDF references
  (the Onshape `.part` files and unused meshes are not copied).
- Licence: Apache-2.0, see `LICENSE` in this folder.

`urdf/so101.xacro` is generated from this URDF by `scripts/so101_urdf_to_xacro.py`
(name prefix, mesh paths, no ROS 1 transmissions; limits, masses, inertias and collisions unchanged).
