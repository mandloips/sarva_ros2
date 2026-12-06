# SARVA — Real-time Guidewire Shape Sensing

SARVA reconstructs the 3D shape of a guidewire or catheter in real time from
**NDI Aurora electromagnetic (EM) sensors** placed along it. A **3D camera**
locates the Aurora **Planar Field Generator (FG)** so that the sensors, the
reconstructed shape, the FG and the camera all appear together in **RViz**,
as a 3D scene and as an annotated 2D camera view.

This repository holds the three parts of the system:

| Folder | What it is | Runs in |
|---|---|---|
| [`ros2_ws/`](ros2_ws) | ROS 2 (Jazzy) workspace, package `my_robot_controller`: receivers, Kalman filter, shape reconstruction, calibration, visualisation | system Python / ROS 2 |
| [`NDI/`](NDI) | NDI Combined API Python sample, extended to stream Aurora sensor poses to ROS 2 over TCP | conda env `ndi` |
| [`sensing/`](sensing) | 3D camera system: FG pose tracking with a RealSense + NVIDIA FoundationPose (plus the older AprilTag detector) | conda env `foundationpose` |

---

## Contents

1. [How it works](#how-it-works)
2. [Hardware](#hardware)
3. [Software requirements](#software-requirements)
4. [Installation](#installation)
5. [Running the system](#running-the-system)
6. [Sensor spacing calibration](#sensor-spacing-calibration)
7. [What you see in RViz](#what-you-see-in-rviz)
8. [Shape reconstruction method](#shape-reconstruction-method)
9. [Coordinate frames](#coordinate-frames)
10. [ROS 2 nodes and topics](#ros-2-nodes-and-topics)
11. [TCP bridges](#tcp-bridges)
12. [Files written at runtime](#files-written-at-runtime)
13. [Troubleshooting](#troubleshooting)
14. [Repository layout](#repository-layout)

---

## How it works

```
 NDI Aurora (3 EM sensors)                        RealSense camera
          │ serial (/dev/ttyUSB0)                         │ USB
          ▼                                               ▼
 NDI/…/ndi_sensor_det.py                     sensing/fg_pose/fg_pose_tracker.py
   (conda env "ndi")                           (conda env "foundationpose")
          │ TCP :64432  JSON poses                  │ :65433 FG pose (JSON)
          │                                         │ :65434 point cloud
          │                                         │ :65435 colour image (JPEG)
          ▼                                         ▼
 ┌──────────────────────────── ROS 2 (fg_tracking.launch.py) ─────────────────────────────┐
 │ emt_receiver ─► /emts/trackers_pose ─► ndi_frame_relay ─► /emts/trackers_pose_ndi       │
 │                                                              │                          │
 │                                     kalman_filter ◄──────────┘                          │
 │                                           │ /emts/trackers_pose_filtered                │
 │                                           ▼                                             │
 │      sensor_calibration ──(yaml)──► curve_fitting ─► /shape/guidewire, /shape/sensors,  │
 │      calibration_gui (button)                         /shape/path                       │
 │                                                                                         │
 │ fg_pose_receiver ─► TF camera ─► fg / ndi, /fg_model      camera_marker ─► camera model │
 │ cam_cloud_receiver ─► /camera/points                                                    │
 │ cam_image_annotator ─► /camera/image_annotated (shape + sensors drawn on the image)     │
 │                                                                                         │
 │                                  RViz (fixed frame: fg_view)                            │
 └─────────────────────────────────────────────────────────────────────────────────────────┘
```

1. **NDI system** reads the three Aurora 6-DOF sensors and sends their
   positions (metres) and orientations (quaternions) to ROS 2. The positions
   are in the FG's own measurement frame. A sensor that is not tracked keeps
   its slot with `NaN` values, so ROS always knows *which* sensor is missing.
2. **Camera system** finds the FG in the camera image using its CAD model
   (FoundationPose), then locks the pose. The camera stays still, so the pose
   is stable and is remembered between runs and while the FG is occluded.
3. **ROS 2** filters the sensor poses (Kalman filter), reconstructs the
   guidewire shape between the sensors, and shows everything in RViz relative
   to the FG.

The shape needs **only the EM sensors**. The camera is for visualisation: it
places the FG, the camera and the real scene around the reconstructed shape.

---

## Hardware

| Item | Used here |
|---|---|
| EM tracker | NDI Aurora with **Planar Field Generator**, connected over USB serial (`/dev/ttyUSB0`) |
| Sensors | 3 × Aurora 6-DOF sensors along the guidewire: S1 (tip), S2 (middle), S3 (base). The S1–S2 gap is short (~60 mm) and the S2–S3 gap is long (~240 mm). |
| Sensor tool definition | `NDI/…/ndcapipy/DDRO-080-051-01_GENERIC.rom` (loaded automatically from the config file) |
| 3D camera | Intel RealSense D405 (streams 1280×720, falls back to 848×480 / 640×480) |
| GPU | NVIDIA GPU with CUDA 12.8+ (developed on an RTX 5060 Laptop GPU, Blackwell `sm_120`) |
| OS | Ubuntu 24.04 + ROS 2 Jazzy |

> **Tip:** keep the FG and the sensors away from large metal objects (for
> example a metal optical table). Metal distorts the EM field and shows up
> as a sensor-dependent position offset.

---

## Software requirements

- **ROS 2 Jazzy** (`ros-jazzy-desktop`), `colcon`, `python3-yaml`,
  `python3-numpy`, `tf2_ros`, `rviz2`, `interactive_markers`
- **Miniconda** at `~/miniconda3`
- conda env **`ndi`**: Python 3.11 with `pyserial`, `future`, `iso8601`, `pyyaml`, `numpy`
  (the NDI `ndtrack` package is used straight from `NDI/ndcapi-py-1.1/CAPISample/ndcapipy`)
- conda env **`foundationpose`**: created by
  `sensing/fg_pose/install_foundationpose.sh` (Python 3.11, PyTorch cu128,
  nvdiffrast, PyTorch3D, pyrealsense2, trimesh, OpenCV, SciPy)
- **ROS 2 middleware:** CycloneDDS is recommended
  (`export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`)

---

## Installation

### 1. Clone

```bash
git clone https://github.com/mandloips/sarva_ros2.git
cd sarva_ros2
```

The paths in this README assume the folders sit where they were developed:
`~/ros2_ws`, `~/SARVA/NDI` and `~/sensing`. Copy or symlink them there, for example:

```bash
ln -s "$PWD/ros2_ws" ~/ros2_ws
mkdir -p ~/SARVA && ln -s "$PWD/NDI" ~/SARVA/NDI
ln -s "$PWD/sensing" ~/sensing
```

### 2. ROS 2 workspace

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

With `--symlink-install`, edits to Python nodes take effect without a rebuild.
Rebuild only after adding files or changing `setup.py`.

### 3. NDI system (conda env `ndi`)

```bash
source ~/miniconda3/bin/activate
conda create -n ndi python=3.11 -y
conda activate ndi
pip install pyserial future iso8601 pyyaml numpy
```

The NDI `ndtrack` package needs no install: `ndi_sensor_det.py` imports it
from its own folder (`CAPISample/ndcapipy`), so run the script from there.

Give your user access to the serial port (log out and in again afterwards):

```bash
sudo usermod -aG dialout $USER
```

### 4. Camera system (conda env `foundationpose`)

FoundationPose is not included in this repository. Clone it next to `fg_pose/`
and download its pretrained weights:

```bash
cd ~/sensing
git clone https://github.com/NVlabs/FoundationPose.git
# Download the weights listed in the FoundationPose README into
# ~/sensing/FoundationPose/weights/ :
#   weights/2023-10-28-18-33-37/   (refiner)
#   weights/2024-01-11-20-02-45/   (scorer)
bash ~/sensing/fg_pose/install_foundationpose.sh
```

The install script creates the env with the CUDA 12.8 toolkit from
conda-forge, so no system CUDA or `sudo` is needed. It builds nvdiffrast,
PyTorch3D (slow) and the FoundationPose C++ extension with the system GCC 13,
because CUDA 12.8 does not support GCC 14.

Check the camera:

```bash
conda activate foundationpose
python ~/sensing/fg_pose/camera_preview.py      # q / ESC to quit
```

---

## Running the system

Start the parts **in this order**. The ROS 2 receivers are TCP servers, so
they must be running before the NDI and camera programs connect.

### Terminal 1: ROS 2 pipeline + RViz

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch my_robot_controller fg_tracking.launch.py          # rviz:=false to skip RViz
```

This also opens a small **Calibration** window with a **CALIBRATE** button.

### Terminal 2: NDI sensors

```bash
source ~/miniconda3/bin/activate
conda activate ndi
cd ~/SARVA/NDI/ndcapi-py-1.1/CAPISample/ndcapipy
python -u ndi_sensor_det.py /dev/ttyUSB0 -t 86400              # -t = seconds to track
```

Each run also writes a CSV recording to `ndcapipy/recording/`.

### Terminal 3: camera / FG tracking

```bash
source ~/miniconda3/bin/activate
conda activate foundationpose
cd ~/sensing/fg_pose
python fg_pose_tracker.py
```

On the **first** run, drag a box around the FG in the camera window and press
**ENTER**. The tracker registers the FG, lets the pose settle, refines it on
the FG's outline and then **locks** it. The locked pose is saved, so later
runs restore it straight away, without any box selection, as long as the
camera has not moved.

| Key | Action |
|---|---|
| `r` | select a new box and re-register |
| `q` / `ESC` | quit |

Useful options (`python fg_pose_tracker.py --help` lists all of them):

| Option | Effect |
|---|---|
| `--fresh` | ignore the saved pose lock and register again |
| `--select` | ignore the saved box and ask for a new one |
| `--width/--height/--fps` | camera stream (default 1280×720 @ 30) |
| `--no-lock` | track every frame instead of locking the pose |
| `--lock-frames N` | frames averaged before locking (default 30) |
| `--max-register-attempts N` | automatic re-registrations if the pose quality is poor (default 4) |
| `--plane-refine` | extra depth-plane refinement (off by default; often less accurate) |
| `--no-edge-refine` | skip the outline refinement |
| `--yaw-deg D` | pin the in-plane rotation of the NDI frame |
| `--no-smooth` | disable the One-Euro pose smoothing |

While locked, the tracker re-checks the pose against depth every 2 s.
If the FG is **occluded**, it keeps the stored pose. If the FG has really
**moved** (3 failed checks in a row), it re-registers automatically.

### Running without the camera

The shape needs only the NDI sensors. Start terminals 1 and 2 and skip
terminal 3. RViz then shows the sensors and the shape in the FG frame, and
the camera displays stay empty.

### Stopping

Press `Ctrl-C` in each terminal (or `q` in the camera window).

---

## Sensor spacing calibration

The shape model needs the **wire length between neighbouring sensors** and
the **order** of the sensors along the wire. Calibrate once per guidewire, or
whenever the sensors are re-mounted.

1. Lay the guidewire **straight** in the field and keep it **still**, with
   all **3 sensors tracked**.
2. Press **CALIBRATE** in the Calibration window (or click the RViz button with
   the *Interact* tool, or run
   `ros2 service call /shape/calibrate std_srvs/srv/Trigger`).
3. The node records for 5 s, then:
   - finds the order tip (S1) → middle (S2) → base (S3). S1–S2 is the short gap.
   - measures both spacings (straight-line distance = wire length, because the wire is straight).
   - records which way each sensor's +Z axis points along the wire.
4. It saves the result only if every check passes:

   | Check | Limit |
   |---|---|
   | all sensors tracked | in ≥ 80 % of the frames |
   | sensors still | position std ≤ 1 mm |
   | wire straight | middle sensor ≤ 3 mm from the tip–base line |
   | sensor axes along the wire | ≤ 10° |

The result is written to `~/.ros/sarva/sensor_calibration.yaml`.
`curve_fitting` and the 2D view reload it automatically, with no restart.
The status appears in the Calibration window and on `/shape/calibration_status`.

A one-shot calibration from the command line:

```bash
ros2 run my_robot_controller sensor_calibration                       # 5 s
ros2 run my_robot_controller sensor_calibration --ros-args -p duration:=10.0
```

Without a calibration file, `curve_fitting` falls back to 59.86 / 242.15 mm and
orders the sensors from their geometry.

---

## What you see in RViz

The RViz config is `ros2_ws/src/my_robot_controller/rviz/fg_tracking.rviz`.
The fixed frame is **`fg_view`**: the FG sits **upright at the origin**, and
everything else is shown relative to it.

| Display | Topic | Shows |
|---|---|---|
| Field Generator | `/fg_model` | FG CAD model |
| Guidewire | `/shape/guidewire` | reconstructed shape (blue line) |
| Shape sensors | `/shape/sensors` | S1 tip (yellow), S2 mid (magenta), S3 base (green) |
| EMT sensors | `/emts/trackers_pose_ndi` | raw sensor poses (arrows) |
| Camera | `/camera_model` | camera body and field of view |
| PointCloud2 | `/camera/points` | live 3D point cloud from the camera |
| Image | `/camera/image_annotated` | live 2D camera view with the shape and sensors drawn on it, and the banner "n/3 EMT sensors tracked" |
| InteractiveMarkers | `/shape_calibration` | CALIBRATE button |

### Missing sensors

| Sensors tracked | Result |
|---|---|
| 3 | full shape S1 → S2 → S3 |
| 2 | shape between the two tracked sensors. The length is the calibrated spacing between them (S1 + S3 uses both spacings added). |
| 1 | only that sensor is shown, with no shape |
| 0 | nothing is drawn |

The display switches back automatically when sensors reappear, and the
`curve_fitting` log reports every change.

---

## Shape reconstruction method

Implemented in `my_robot_controller/shape_reconstruction.py`. It follows
[mandloips/shape_sensing_experiments](https://github.com/mandloips/shape_sensing_experiments):

1. **Order** the sensors tip → base (from the calibration).
2. **Tangents:** each sensor's +Z axis, with the sign from the calibration
   so that it points towards the base.
3. **One cubic Bézier per segment** between neighbouring sensors. The end
   points are the sensor positions, and the control points lie along the
   tangents. The two control-point distances are solved by a minimum-norm
   Gauss–Newton step, starting from L/3, so that the **arc length equals the
   calibrated spacing** L.
4. **Resample** the whole curve at equal arc length (default 300 points).

### Filtering

`kalman_filter.py` filters each sensor independently:

- **Position:** constant-velocity Kalman filter (state = position + velocity,
  white-noise acceleration). It follows a moving wire without the lag of a
  plain low-pass filter.
- **Orientation:** random-walk Kalman filter on the quaternion, with sign
  continuity and renormalisation.
- **Tuning** (in `fg_tracking.launch.py`), matched to the measured Aurora
  noise of about 0.03 mm: `position_meas_std 3e-5 m`, `position_accel_std 0.1 m/s²`,
  `orientation_meas_std 3e-4`, `orientation_process_std 0.3`.
- An untracked sensor passes through as `NaN`. A sensor that returns after
  more than 0.5 s starts with a fresh filter.

---

## Coordinate frames

```
camera_link ─(static)─► camera_color_optical_frame ─(FoundationPose)─► fg   (FG CAD frame)
                                                                    └─► ndi  (NDI measurement frame)
ndi ─(static, 90° about Y)─► fg_view   (display frame: FG upright, RViz fixed frame)
```

| Frame | Definition |
|---|---|
| `ndi` | Aurora Planar FG measurement frame: origin at the **centre of the FG's front face**, **+X down**, **+Y left**, **+Z into the FG** (sensors in front of the FG have negative Z). From the NDI datasheet DDDS-610-339-01. |
| `fg` | the FG CAD model frame (`sensing/planar fg.obj`, metres) |
| `fg_view` | `ndi` rotated so that the FG stands upright in RViz |
| `camera_color_optical_frame` | RealSense colour optical frame (z forward, x right, y down) |

Raw Aurora poses arrive in the `ndi` frame. `ndi_frame_relay` only stamps
them with frame `ndi`, so they line up with the camera-detected FG.

---

## ROS 2 nodes and topics

All nodes are in the `my_robot_controller` package. Run any of them with
`ros2 run my_robot_controller <name>`.

### FG-tracking pipeline (`fg_tracking.launch.py`)

| Node | Input | Output |
|---|---|---|
| `emt_receiver` | TCP :64432 (NDI) | `/emts/trackers_pose` (PoseArray) |
| `ndi_frame_relay` | `/emts/trackers_pose` | `/emts/trackers_pose_ndi` (frame `ndi`) |
| `kalman_filter` | `/emts/trackers_pose_ndi` | `/emts/trackers_pose_filtered` |
| `curve_fitting` | `/emts/trackers_pose_filtered`, calibration yaml | `/shape/guidewire` (Marker), `/shape/sensors` (MarkerArray), `/shape/path` (Path) |
| `sensor_calibration` | `/emts/trackers_pose` (raw) | `~/.ros/sarva/sensor_calibration.yaml`; service `/shape/calibrate`; `/shape/calibration_status`; interactive marker `/shape_calibration` |
| `calibration_gui` | – | Tk window with the CALIBRATE button (calls `/shape/calibrate`) |
| `fg_pose_receiver` | TCP :65433 (camera) | TF `camera_color_optical_frame → fg / ndi`, `/fg_model` |
| `camera_marker` | TF | `/camera_model` (camera body and field of view) |
| `cam_cloud_receiver` | TCP :65434 | `/camera/points` (PointCloud2) |
| `cam_image_annotator` | TCP :65435, `/shape/path`, `/emts/trackers_pose_ndi`, TF | `/camera/image_annotated`; `/camera/image_raw` and `/camera/camera_info` (only when subscribed) |

Large camera messages use **RELIABLE** QoS and are rate- and size-capped
(image ≤ 960 px wide at ≤ 8 Hz) to keep RViz responsive.

### Original AprilTag pipeline (`sarva_pipeline.launch.py`)

The earlier setup located the FG with AprilTags (`sensing/april_tag_det.py`):
`emt_receiver` + `cam3d_receiver` (TCP :65432) → `sensor_pose_transformer` →
`kalman_filter` → `curve_fitting` (positions scaled ×10, `world → map`),
shown with `rviz/sarva.rviz` and the rig STL (`stl_viewer`). See
[`ros2_ws/README.md`](ros2_ws/README.md) for that pipeline and for the
recorded / simulated data tools (`data_receiver`, `tcp_receiver`,
`noise_generator`, `ground_truth`).

---

## TCP bridges

The conda programs and ROS 2 run in different Python environments, so they
talk over local TCP sockets:

| Port | From → to | Format |
|---|---|---|
| 64432 | `ndi_sensor_det.py` → `emt_receiver` | one JSON line per frame: `{"positions": [[x,y,z],…], "rotations": [[qx,qy,qz,qw],…], "type": […]}`. Metres; `NaN` for untracked sensors. |
| 65433 | `fg_pose_tracker.py` → `fg_pose_receiver` | JSON lines: camera → FG and camera → NDI poses, plus status |
| 65434 | `fg_pose_tracker.py` → `cam_cloud_receiver` | binary, header `b'PCLD'` + XYZRGB points |
| 65435 | `fg_pose_tracker.py` → `cam_image_annotator` | binary, header `b'IMGJ'` + camera intrinsics K + JPEG |
| 65432 | `april_tag_det.py` → `cam3d_receiver` | AprilTag pipeline only |

---

## Files written at runtime

| File | Written by | Purpose |
|---|---|---|
| `~/.ros/sarva/sensor_calibration.yaml` | `sensor_calibration` | sensor order, spacings, tangent signs |
| `~/.ros/sarva/fg_pose_lock.json` | `fg_pose_tracker.py` | locked FG pose; restored on start (`--fresh` ignores it) |
| `sensing/fg_pose/last_box.json` | `fg_pose_tracker.py` | last selection box (with K, converted automatically between resolutions) |
| `sensing/fg_pose/debug/` | `fg_pose_tracker.py` | debug dumps from the lock step |
| `NDI/…/ndcapipy/recording/*.csv` | `ndi_sensor_det.py` | raw Aurora recording of every run |

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Could not connect to ROS 2 receiver` | Start the ROS 2 launch first. |
| NDI `Connection failed` | Check the port (`ls /dev/ttyUSB*`) and `dialout` membership, and that the Aurora is powered on. |
| RViz image says "No Image" or the point cloud is missing | Make sure the camera tracker is running and the ROS log shows "camera image/cloud connected". The Image and PointCloud2 displays must use **Reliable** QoS. |
| FG registered on the wrong face | Press `r` and draw a tighter box around the FG's front face, or run with `--fresh --select`. |
| Camera was moved | Run `fg_pose_tracker.py --fresh` (the tracker also detects a moved FG and re-registers by itself). |
| Shape missing, only sensors shown | Fewer than 2 sensors tracked. Check the banner in the 2D view and the `curve_fitting` log. |
| Calibration "NOT saved" | Follow the message: keep the wire still and straight, and make sure all 3 sensors are tracked. |
| One sensor is offset from the real wire | Usually EM distortion from nearby metal. Move the setup away from metal or raise it on a non-metal spacer, then recalibrate. |
| Desktop or RViz stutters while the tracker runs | CPU threads are capped at 2 (`OMP_NUM_THREADS`). Lower `--width/--height` if it is still slow. |
| `nvdiffrast` build fails | Use the system GCC 13 (`CC=/usr/bin/gcc CXX=/usr/bin/g++`), as the install script does. |

---

## Repository layout

```
sarva_ros2/
├── ros2_ws/
│   ├── README.md                         # workspace notes (incl. the AprilTag pipeline)
│   └── src/my_robot_controller/
│       ├── my_robot_controller/          # node source code
│       │   ├── emt_receiver.py           # NDI TCP → /emts/trackers_pose
│       │   ├── ndi_frame_relay.py        # stamp poses in the 'ndi' frame
│       │   ├── kalman_filter.py          # CV position KF + quaternion KF
│       │   ├── shape_reconstruction.py   # Bézier shape model, calibration I/O
│       │   ├── curve_fitting.py          # real-time shape node
│       │   ├── sensor_calibration.py     # spacing/order calibration
│       │   ├── calibration_gui.py        # CALIBRATE button window
│       │   ├── fg_pose_receiver.py       # camera FG pose → TF + FG model
│       │   ├── camera_marker.py          # camera model in RViz
│       │   ├── cam_cloud_receiver.py     # point cloud bridge
│       │   ├── cam_image_annotator.py    # annotated 2D camera view
│       │   └── …                         # AprilTag pipeline, simulation and tutorial nodes
│       ├── launch/                       # fg_tracking / sarva_pipeline launch files
│       ├── rviz/                         # fg_tracking.rviz, sarva.rviz
│       ├── meshes/  urdf/  data/         # FG and rig meshes, URDF, recorded data
│       ├── setup.py  package.xml
├── NDI/
│   ├── run ndi system.txt                # quick start
│   └── ndcapi-py-1.1/                    # NDI Combined API for Python
│       └── CAPISample/ndcapipy/
│           ├── ndi_sensor_det.py         # Aurora → ROS 2 TCP streamer
│           ├── DDRO-080-051-01_GENERIC.rom
│           └── recording/                # CSV recordings
└── sensing/
    ├── planar fg.obj / planar fg.STL     # FG CAD model
    ├── april_tag_det.py                  # earlier AprilTag-based FG detector
    └── fg_pose/
        ├── fg_pose_tracker.py            # FoundationPose FG tracker + bridges
        ├── camera_preview.py             # RealSense preview
        ├── install_foundationpose.sh     # builds the 'foundationpose' env
        └── last_box.json                 # saved selection box
```

**Not in the repository** (too large, or re-created by the install steps):
`sensing/FoundationPose/` (NVlabs code + weights), `sensing/librealsense/`,
the ROS `build/ install/ log/` folders and `sensing/fg_pose/debug/`.
