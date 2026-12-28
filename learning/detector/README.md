# Training the floor object network

A small network (0.57 M parameters) that marks toy blocks, marker pens and balls in the colour picture. Its first layers
come from MobileNetV2 with ImageNet weights. It is trained on simulated pictures only, on a laptop CPU (about 80
minutes), and runs on the robot in the OpenCV that ROS 2 Humble already uses, about 0.1 s per picture.
How well it works: [results/objects](../../results/objects/README.md).

| file | what it does |
|---|---|
| `data.py` | makes label pictures; changes floor, colours, shadows, zoom and light at random for the training |
| `model.py` | the network |
| `train.py` | trains, keeps the epoch that is best on the validation pictures, exports it |
| `export.py` | writes the ONNX file in a form that OpenCV 4.5 can read, and compares the outputs |

## Steps

Pictures, with the workspace sourced (seeds of the published network):

```bash
ros2 launch jgb_rover_bringup bringup_sim.launch.py headless:=true headless_rendering:=true rviz:=false \
    camera_pitch:=0.436 slam:=false world:=apartment
ros2 run jgb_rover_objects generate_dataset --world apartment --out ~/magpie_data/train_a --images 400 --seed 5000 \
    --max-distance 2.0 --min-pixels 4
```

| folder | room | pictures | seed | used for |
|---|---|---|---|---|
| `train_a`, `train_b`, `train_c` | apartment | 400 each | 5000, 6000, 7000 | training |
| `val_apartment` | apartment | 100 | 4000 | choosing the epoch and settings |
| `test_workshop` | workshop | 150 | 2000 | test of the first network, validation since then |
| `test_apartment` | apartment | 100 | 3000 | test |
| `test_gallery` | gallery | 150 | 8000 | test in a room never used before |

Training, in its own environment and not in the ROS one:

```bash
python3 -m venv ~/.venvs/magpie_train
~/.venvs/magpie_train/bin/pip install -r requirements.txt     # CPU only: add --extra-index-url https://download.pytorch.org/whl/cpu
D=~/magpie_data; P=~/.venvs/magpie_train/bin/python
$P data.py $D/train_a $D/train_b $D/train_c $D/val_apartment $D/test_workshop
$P train.py --train $D/train_a $D/train_b $D/train_c --val $D/val_apartment $D/test_workshop --out $D/runs/planks
cp $D/runs/planks/floor_objects.onnx ../../ros2_ws/src/jgb_rover_objects/networks/
```

Comparison with the detector that needs no training:

```bash
ros2 run jgb_rover_objects compare_detectors --data ~/magpie_data/test_gallery --out results/objects/compare_test_gallery.json
```
