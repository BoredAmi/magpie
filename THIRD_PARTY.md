# Third-party files

The code and the rover's CAD parts in this repository are under the [MIT licence](LICENSE).
These files come from other projects and keep their own licences:

| files | from | licence |
|---|---|---|
| `ros2_ws/src/jgb_rover_description/third_party/so101/` (URDF and arm meshes), and `urdf/so101.xacro` generated from it | [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), commit `141aea7` ([details](ros2_ws/src/jgb_rover_description/third_party/so101/SOURCE.md)) | Apache-2.0 ([text](ros2_ws/src/jgb_rover_description/third_party/so101/LICENSE)) |
| `ros2_ws/src/jgb_rover_objects/networks/floor_objects.onnx`: its first layers were trained further from the ImageNet weights of MobileNetV2 | [torchvision](https://github.com/pytorch/vision) | BSD-3-Clause |
| `firmware/rp2040/pico_sdk_import.cmake`, `firmware/rp2040/pio/quadrature_encoder.pio`, `firmware/rp2040/pio/ws2812.pio` | Raspberry Pi Pico SDK and examples | BSD-3-Clause |

`ros2_ws/src/jgb_rover_bringup/config/slam_toolbox.yaml` started from the example parameters of
[slam_toolbox](https://github.com/SteveMacenski/slam_toolbox).

The RPLIDAR driver ([sllidar_ros2](https://github.com/Slamtec/sllidar_ros2)) is not included; the
quick start clones it.
