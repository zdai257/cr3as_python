# GraspNet inference (CS3AS wrist camera)

Inference-only wrapper around [graspnet-baseline](https://github.com/graspnet/graspnet-baseline) (CVPR 2020 GraspNet-1Billion). This package does **not** train or modify the model. It turns one RGB snapshot (+ depth or a point cloud) into parallel-jaw pose proposals, then expresses them in the **flange / TCP / base** frames of the Dobot CS3AS + DH **PGEA-50-26**.

Cameras are selected in `config/robot.yaml` (`perception.camera`: `uvc` | `realsense` | `k4a`). The ELP **06MT-KL170IR** is one **UVC RGB** example. Intel **RealSense D435i** and **Azure Kinect DK** provide live aligned RGB-D, which GraspNet consumes directly (no synthetic table when depth is present).

## Cell geometry (nominal)

| Frame | Notes |
|-------|--------|
| Flange | CS3AS tool flange. PGEA TCP is **118 mm** along +Z. |
| Camera | 3D-printed clamp [`models/camera_holder/cr3_camera_half_clear.step`](../../../models/camera_holder/README.md) is the **ELP** wrist CAD. Optical axis ≈ flange +Z, **5° inward**. `t_flange_cam_mm ≈ [91.66, 0, 57.07]`. **Recalibrate when swapping a D435i or Kinect.** **`calibrated: false` until you run an eye-in-hand calibration.** |
| Gripper | Jaw gap **1.2–27.2 mm**, fingers **18 mm**. Grasps outside that are dropped unless `--no-gripper-filter`. |

06MT-KL170IR (UVC example): OV2710, 1920×1080 @ 30 FPS MJPEG, ~170° fisheye. Pinhole `fx/fy` in `config/robot.yaml` is a placeholder — calibrate (or undistort the fisheye) before trusting metric poses. D435i / Kinect overwrite `fx/fy/cx/cy` from the live SDK when the device opens.

## Weights (you download these)

Do **not** commit the tarballs. Put them in `weights/graspnet/`.

`perception.graspnet.checkpoint_by_driver` picks RealSense vs Kinect weights from the active camera driver unless you pass an explicit checkpoint:

| File | Typical camera | Google Drive | Baidu Pan |
|------|----------------|-----------|-----------|
| `checkpoint-rs.tar` (RealSense, also the UVC default) | D435i / UVC | [drive](https://drive.google.com/file/d/1hd0G8LN6tRpi4742XOTEisbTXNZ-1jmk/view?usp=sharing) | [pan](https://pan.baidu.com/s/1Eme60l39tTZrilF0I86R5A) |
| `checkpoint-kn.tar` (Kinect) | Azure Kinect DK | [drive](https://drive.google.com/file/d/1vK-d0yxwyJwXHYWOtH1bDMoe--uZ2oLX/view?usp=sharing) | [pan](https://pan.baidu.com/s/1QpYzzyID-aG5CgHjPFNB9g) |

```bash
mkdir -p weights/graspnet
# after download:
ls weights/graspnet/checkpoint-rs.tar
```

Point `perception.graspnet.checkpoint` at that file if you store it somewhere else.

## Install graspnet-baseline (optional, for the real network)

PyTorch + compiled PointNet++ / KNN ops. CPU works; CUDA is much faster.

```bash
git clone https://github.com/graspnet/graspnet-baseline.git third_party/graspnet-baseline
cd third_party/graspnet-baseline
pip install -r requirements.txt
cd pointnet2 && python setup.py install && cd ..
cd knn && python setup.py install && cd ..
pip install git+https://github.com/graspnet/graspnetAPI.git
```

RGB-D camera SDKs are optional extras, not package requirements:

```bash
pip install pyrealsense2   # Intel RealSense D435i
pip install pyk4a          # Azure Kinect DK (+ Azure Kinect SDK)
```

Without graspnet-baseline / without a checkpoint, `GraspNetEngine` still runs a **geometric** top-down fallback so the transform chain and PGEA width filter can be developed offline.

## Run

```bash
# Offline smoke run: perception.offline_input in robot.yaml
# (default = graspnet-baseline's example image + its exact intrinsics)
python hrc/examples/grasp_snapshot.py

# Live camera: bare --camera = RealSense D435i; device SDK supplies the intrinsics
python hrc/examples/grasp_snapshot.py --camera
python hrc/examples/grasp_snapshot.py --camera k4a

# Your own RGB-D files: set offline_input width/height/fx/fy/cx/cy, or pass --meta
python hrc/examples/grasp_snapshot.py --rgb shot.png --depth depth.png --workspace-mask mask.png --meta meta.mat
```

`--camera` and the offline file options are mutually exclusive. Offline images
whose resolution does not match `offline_input` (and have no `--meta`) are
rejected rather than unprojected with the wrong K.

**PGEA-50-26 filter (on by default).** Grasps are kept only if the jaw gap fits
1.2–27.2 mm (+0.5 mm slack) and GraspNet `depth` ≤ 18 mm (finger length from the
URDF); it runs after collision checking and before NMS. Tune via
`perception.graspnet.gripper_*`, disable per run with `--no-gripper-filter`.
GraspNet's example scene contains only objects wider than the PGEA stroke
(narrowest raw proposal ≈ 30 mm), so the default smoke run reports 0 feasible
grasps — add `--no-gripper-filter` to see the full GraspNet output there.

Reproduce the official graspnet-baseline demo (same inputs, same post-processing):

```bash
python hrc/examples/grasp_snapshot.py --no-gripper-filter --top 50 --seed 0
```

### Getting overlays that line up

* **Intrinsics must belong to the images.** The depth→cloud unprojection and the
  overlay projection both use `engine.intr`. For files, pass the capture camera's
  `meta.mat` (`--meta` / `--example-dir`); the demo images use
  `fx=631.55 fy=631.21 cx=638.44 cy=366.50`, *not* the GraspNet-1Billion dataset
  D435 values (927.17 / 651.32 …). Live RealSense/Kinect frames carry their own K.
* **Grasp frame.** `rotation_cam` columns are GraspNet's: **X = approach**,
  **Y = jaw closing**, **Z = finger height**. The centre sits between the jaws and the
  fingertips are `depth` further along +X. (This is *not* the Dobot TCP convention,
  where tool Z is the approach axis — remap before commanding motion.)
* **Post-processing** (`postprocess.py`, numpy ports, verified identical to
  graspnetAPI/open3d/grasp_nms): collision check on the **full** masked cloud
  (`collision_thresh`, `voxel_size`, `approach_dist`) then grasp NMS
  (`nms_translation_m`, `nms_rotation_deg`). Use `--no-nms` / `--collision-thresh 0`
  to see the raw network clusters.
* The overlay colours grasps like graspnetAPI (red = high score, blue = low) and
  dims pixels outside the workspace mask.

Library:

```python
from hrc.perception.camera import make_camera
from hrc.perception.graspnet import GraspNetEngine
engine = GraspNetEngine(cfg)          # cfg from load_robot_config()
result = engine.propose_from_camera(make_camera(cfg), tcp_pose_mm=robot.current_pose())
for g in result.top(10):
    print(g.score, g.width_mm, g.pose_in(result.T_base_cam_mm))
```

`result.as_dicts()` includes `pose_flange_mm_deg` and `pose_tcp_mm_deg` (Dobot `[x,y,z,rx,ry,rz]`). GraspNet’s grasp centre is treated as the **jaw centre ≈ PGEA TCP**. Confirm with a calibration board before commanding motion.

## Depth sources

1. Live aligned RGB-D from RealSense (`perception.camera: realsense`) or Azure Kinect (`k4a`). Depth on `CameraFrame` is **metres**.
2. `--depth` PNG / NPY (uint16 mm or float metres).
3. Organized / Nx3 cloud `--cloud cloud.npy` (metres, camera frame).
4. Otherwise a synthetic table at ~0.42 m so the pipeline is runnable on a laptop (RGB-only UVC).

A 170° RGB fisheye cannot invent metric depth. For real grasps from UVC, add a depth camera, a calibrated stereo pair, or an external depth estimator; this wrapper will consume whatever cloud you pass.
