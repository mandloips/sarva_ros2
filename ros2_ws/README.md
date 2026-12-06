# SARVA ROS 2 workspace

ROS 2 (Jazzy) workspace for SARVA shape sensing. The `my_robot_controller`
package receives poses from the **NDI Aurora EMT sensors** and the **3D camera
(RealSense + AprilTags)**. It transforms and filters them, then reconstructs
the catheter shape for viewing in RViz.

## Data flow

```
NDI system (ndi_sensor_det.py) --TCP :64432--> emt_receiver   --> /emts/trackers_pose  --+
                                                                                       |
3D camera  (april_tag_det.py)  --TCP :65432--> cam3d_receiver --> /emts/fiducial_pose  --+--> sensor_pose_transformer
                                                                                                   |
                                                                                        /emts/trackers_pose_a
                                                                                                   |
                                                                                             kalman_filter
                                                                                                   |
                                                                                    /emts/trackers_pose_filtered
                                                                                                   |
                                                                                             curve_fitting --> /catheter_visual (Marker)
                                                                                                           --> static TF world -> map

stl_viewer --> /exp_rig_model (Marker, experimental rig STL)
```

All poses are published as `geometry_msgs/PoseArray` in the `map` frame.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` means edits to Python files take effect without a rebuild.
You only need to rebuild after adding new files or changing `setup.py`.

## Run the live pipeline

1. **Start ROS 2 first.** The receivers are TCP servers, and the sensor
   scripts connect to them.

   ```bash
   ros2 launch my_robot_controller sarva_pipeline.launch.py
   ```

   Launch arguments:

   | Argument    | Default | Effect                                     |
   |-------------|---------|--------------------------------------------|
   | `rviz`      | `true`  | Open RViz with `rviz/sarva.rviz`           |
   | `rig_model` | `true`  | Publish the experimental rig STL           |

2. **Start the NDI system** in another terminal (see `NDI/run ndi system.txt`):

   ```bash
   source ~/miniconda3/bin/activate
   conda activate ndi
   python ndi_sensor_det.py /dev/ttyUSB0 -t 30
   ```

3. **Start the 3D camera system** in another terminal:

   ```bash
   python3 april_tag_det.py --help   # see the available options
   ```

## Real-time shape sensing (FG tracking mode)

`fg_tracking.launch.py` runs the shape pipeline in the FG's NDI frame (metres):

```
/emts/trackers_pose_ndi -> kalman_filter -> /emts/trackers_pose_filtered
                        -> curve_fitting -> /shape/guidewire (Marker), /shape/sensors, /shape/path
```

The method follows [shape_sensing_experiments](https://github.com/mandloips/shape_sensing_experiments):
sensors ordered tip (S1) -> middle (S2) -> base (S3), tangent = sensor +Z, one
cubic Bezier per segment with arc length = calibrated spacing, resampled at
equidistant arc length. The shape is also drawn on the 2D camera view.

### Sensor spacing calibration (do this once per guidewire)

1. Hold the guidewire **straight and still** in the field.
2. Run:
   ```bash
   ros2 run my_robot_controller sensor_calibration
   ```
   It collects 5 s (`-p duration:=10.0` for longer), finds the sensor order
   (S1-S2 is the short gap, S2-S3 the long one), measures both spacings, checks
   that the wire was still, straight and that each sensor's +Z lies along it,
   and saves `~/.ros/sarva/sensor_calibration.yaml`.
3. `curve_fitting` and the 2D view reload the file automatically.

Without a calibration file, `curve_fitting` uses the reference spacings
(59.86 / 242.15 mm) and orders sensors from their geometry.

## Nodes

Run any node on its own with `ros2 run my_robot_controller <executable>`.

### Live pipeline

| Executable                | Subscribes                          | Publishes                                  |
|---------------------------|-------------------------------------|--------------------------------------------|
| `emt_receiver`            | TCP `localhost:64432` (NDI)         | `/emts/trackers_pose`                      |
| `cam3d_receiver`          | TCP `localhost:65432` (3D camera)   | `/emts/fiducial_pose`                      |
| `sensor_pose_transformer` | `/emts/trackers_pose`, `/emts/fiducial_pose` | `/emts/trackers_pose_a`           |
| `kalman_filter`           | `/emts/trackers_pose_a`             | `/emts/trackers_pose_filtered`             |
| `curve_fitting`           | `/emts/trackers_pose_filtered`      | `/catheter_visual`, static TF `world → map` |
| `stl_viewer`              | –                                   | `/exp_rig_model`                           |

### Recorded / simulated data

| Executable        | Subscribes                    | Publishes                                     |
|-------------------|-------------------------------|-----------------------------------------------|
| `data_receiver`   | `data/sstest02.csv` (replayed at 40 Hz) | `/emts/trackers_pose`, `/emts/truth_pose` |
| `tcp_receiver`    | TCP `localhost:65431` (Blender) | `/emts/trackers_pose`, `/emts/truth_pose`   |
| `noise_generator` | `/emts/trackers_pose`         | `/emts/trackers_pose_noisy` (params `rms_pos`, `rms_rot`) |
| `ground_truth`    | `/emts/truth_pose`            | `/ground_truth_visual`                        |

### Tutorial

`test_node`, `draw_circle` (needs `turtlesim`).

## Package layout

```
src/my_robot_controller/
├── my_robot_controller/   # node source code
├── stl_viewer.py          # rig mesh publisher
├── launch/                # sarva_pipeline.launch.py
├── rviz/                  # sarva.rviz display config
├── urdf/, meshes/         # CAD model and STL meshes
└── data/                  # recorded sensor data for playback
```

## Known issues

- `stl_viewer.py` loads the mesh from the hard-coded path
  `file:///home/priyansh/ros2_ws/src/my_robot_controller/meshes/exp_rig_v03.stl`,
  so it only works when the workspace is at that location.
- `data_receiver` and `noise_generator` import SciPy. The system SciPy
  (1.11) does not support NumPy 2.x, so these nodes may fail to import if
  NumPy 2 is installed. `curve_fitting` has no SciPy dependency.
