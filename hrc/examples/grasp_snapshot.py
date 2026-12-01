#!/usr/bin/env python3
"""One-shot GraspNet proposals from a live RGB-D camera or from files.

Two input modes:

  * --camera [DRIVER]   live capture (default driver: realsense = D435i).
                        Intrinsics come from the device SDK; the
                        perception.cameras.<driver> block in robot.yaml is only
                        the fallback / stream configuration.
  * (no --camera)       offline files. Defaults, resolution and intrinsics come
                        from perception.offline_input in robot.yaml, which
                        points at graspnet-baseline's official example image.

  # Smoke run: official example image with its own intrinsics
  python hrc/examples/grasp_snapshot.py

  # Live D435i (or another driver)
  python hrc/examples/grasp_snapshot.py --camera
  python hrc/examples/grasp_snapshot.py --camera k4a

  # Your own captures (set offline_input intrinsics, or pass that camera's meta.mat)
  python hrc/examples/grasp_snapshot.py --rgb shot.png --depth depth.png --workspace-mask mask.png --meta meta.mat
  python hrc/examples/grasp_snapshot.py --example-dir path/with/color_depth_mask_meta

The PGEA-50-26 width/depth filter is ON by default; --no-gripper-filter shows
everything GraspNet proposes (its widths go up to 100 mm).
"""

from __future__ import annotations

import argparse
import copy
import json
import os
import sys
from datetime import datetime
from pathlib import Path

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

import numpy as np  # noqa: E402

from dobot_sdk import load_robot_config  # noqa: E402
from dobot_sdk.config import Cfg  # noqa: E402
from hrc.perception.graspnet import CameraIntrinsics, GraspNetEngine, save_grasp_overlay  # noqa: E402
from hrc.perception.graspnet.engine import _g, _section, rgbd_from_camera  # noqa: E402

FILE_ARGS = ("rgb", "depth", "workspace_mask", "meta", "example_dir", "cloud")


def parse_args():
  parser = argparse.ArgumentParser(
    description="CS3AS GraspNet snapshot",
    formatter_class=argparse.ArgumentDefaultsHelpFormatter,
  )

  src = parser.add_argument_group("live camera")
  src.add_argument(
    "--camera",
    nargs="?",
    const="realsense",
    default=None,
    metavar="DRIVER",
    help="capture from a live camera (realsense|k4a|uvc); bare --camera = realsense (D435i)",
  )
  src.add_argument("--ip", default=None, help="robot IP for the live TCP pose (base-frame output)")

  off = parser.add_argument_group(
    "offline files (used when --camera is absent; defaults from perception.offline_input)"
  )
  off.add_argument("--rgb", default=None, help="RGB image (png/jpg)")
  off.add_argument("--depth", default=None, help="depth png/npy registered to the RGB image")
  off.add_argument("--workspace-mask", default=None, help="mask image; non-zero pixels are kept")
  off.add_argument("--meta", default=None, help="meta.mat (intrinsic_matrix, factor_depth); overrides offline_input K")
  off.add_argument("--example-dir", default=None, help="dir with color.png, depth.png, workspace_mask.png, meta.mat")
  off.add_argument("--cloud", default=None, help="Nx3 float32 npy, camera frame, metres (skips depth)")

  gn = parser.add_argument_group("GraspNet")
  gn.add_argument("--checkpoint", default=None)
  gn.add_argument("--top", type=int, default=10)
  gn.add_argument("--seed", type=int, default=None, help="fix the point-sampling RNG")
  gn.add_argument("--collision-thresh", type=float, default=None, help="0 disables collision filtering")
  gn.add_argument("--no-nms", action="store_true", help="skip grasp NMS")
  gn.add_argument(
    "--no-gripper-filter",
    action="store_true",
    help="keep grasps the PGEA-50-26 cannot execute (width > 27.2 mm or depth > finger length)",
  )

  out = parser.add_argument_group("output")
  out.add_argument("--out", default="./data/live_results", help="a .json path, or a directory ('' disables)")
  out.add_argument("--vis-dir", default="./data/live_results", help="directory for RGB + overlay PNGs")
  out.add_argument("--no-visualization", action="store_true")

  args = parser.parse_args()
  if args.camera is not None:
    clash = [f"--{a.replace('_', '-')}" for a in FILE_ARGS if getattr(args, a) is not None]
    if clash:
      parser.error(f"--camera cannot be combined with offline inputs: {', '.join(clash)}")
  return args


def _with_driver(cfg, driver):
  if not driver:
    return cfg
  data = copy.deepcopy(cfg.to_dict())
  data.setdefault("perception", {})["camera"] = driver
  return Cfg(data)


def _repo_path(p) -> Path:
  path = Path(str(p)).expanduser()
  return path if path.is_absolute() else Path(ROOT) / path


def _load_image(path):
  path = Path(path)
  if path.suffix.lower() == ".npy":
    return np.load(path)
  try:
    import cv2
  except ImportError as exc:
    raise SystemExit("pip install opencv-python-headless to load images") from exc
  bgr = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
  if bgr is None:
    raise SystemExit(f"cannot read {path}")
  if bgr.ndim == 3 and bgr.shape[2] == 3:
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
  return bgr


def _load_mask(path):
  mask = _load_image(path)
  if mask.ndim == 3:
    mask = mask[..., 0]
  return (np.asarray(mask) > 0).astype(np.uint8)


def _capture_live(args, cfg, engine):
  """Live RGB-D frame; intrinsics from the device. Returns (rgb, depth_m, tcp, joints, kin)."""
  from hrc.perception.camera import make_camera

  print(f"[input] live camera: {args.camera}")
  cam = make_camera(cfg)
  try:
    cam.open()
    rgb, depth, frame = rgbd_from_camera(cam)
    engine.apply_frame_intrinsics(frame)
  finally:
    cam.close()
  if rgb is None:
    raise SystemExit("camera opened but returned no frame")

  tcp = joints = kin = None
  try:
    from hrc.robot import CS3ASRobot

    kwargs = {"ip": args.ip} if args.ip else {}
    with CS3ASRobot.from_config(**kwargs) as robot:
      tcp = robot.current_pose()
      joints = robot.current_joints()
      kin = robot.kin
  except Exception as exc:
    print(f"robot pose skipped ({exc})")
  return rgb, depth, tcp, joints, kin


def _load_offline(args, cfg, engine):
  """Files + intrinsics. Returns (rgb, depth, workspace_mask, depth_factor, cloud)."""
  off = _section(cfg, "perception", "offline_input")

  if args.example_dir:
    d = Path(args.example_dir)
    for attr, name in (
      ("rgb", "color.png"), ("depth", "depth.png"),
      ("workspace_mask", "workspace_mask.png"), ("meta", "meta.mat"),
    ):
      if getattr(args, attr) is None and (d / name).is_file():
        setattr(args, attr, str(d / name))

  custom = any(getattr(args, a) is not None for a in ("rgb", "depth", "workspace_mask", "cloud"))
  if custom:
    # Never mix the user's images with the example's depth/mask.
    rgb_p, depth_p, mask_p = args.rgb, args.depth, args.workspace_mask
    print("[input] files from the command line")
  else:
    rgb_p, depth_p, mask_p = (_g(off, k, None) for k in ("rgb", "depth", "workspace_mask"))
    if not rgb_p:
      raise SystemExit("no --camera and no perception.offline_input.rgb in robot.yaml")
    rgb_p, depth_p, mask_p = (None if p in (None, "", "None") else str(_repo_path(p)) for p in (rgb_p, depth_p, mask_p))
    print("[input] perception.offline_input (robot.yaml)")

  rgb = None if rgb_p is None else _load_image(rgb_p)
  depth = None if depth_p is None else _load_image(depth_p)
  mask = None if mask_p is None else _load_mask(mask_p)
  cloud = None if args.cloud is None else np.load(args.cloud)
  for name, p in (("rgb", rgb_p), ("depth", depth_p), ("workspace_mask", mask_p)):
    print(f"  {name:15s} {p}")

  # Intrinsics: offline_input, overridden by --meta.
  intr = CameraIntrinsics.from_section(off)
  depth_factor = float(_g(off, "depth_factor", 1000.0))
  if args.meta:
    from scipy.io import loadmat

    meta = loadmat(args.meta)
    K = np.asarray(meta["intrinsic_matrix"], dtype=np.float64)
    intr.fx, intr.fy, intr.cx, intr.cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])
    depth_factor = float(np.asarray(meta["factor_depth"]).squeeze())
    print(f"  intrinsics      {args.meta}")
    if rgb is not None:
      intr.height, intr.width = int(rgb.shape[0]), int(rgb.shape[1])
  else:
    print("  intrinsics      perception.offline_input")
    if rgb is not None and (int(rgb.shape[1]), int(rgb.shape[0])) != (intr.width, intr.height):
      raise SystemExit(
        f"image is {rgb.shape[1]}x{rgb.shape[0]} but perception.offline_input intrinsics are for "
        f"{intr.width}x{intr.height}: set offline_input.width/height/fx/fy/cx/cy for this camera "
        "or pass --meta"
      )
  engine.intr = intr

  if rgb is not None and depth is not None and rgb.shape[:2] != np.asarray(depth).shape[:2]:
    raise SystemExit(
      f"RGB {rgb.shape[:2]} and depth {np.asarray(depth).shape[:2]} differ: "
      "depth must be registered/aligned to the colour image"
    )
  return rgb, depth, mask, depth_factor, cloud


def main() -> int:
  args = parse_args()
  cfg = _with_driver(load_robot_config(), args.camera)
  engine = GraspNetEngine(cfg, checkpoint=args.checkpoint)
  if args.seed is not None:
    engine.seed = int(args.seed)
  if args.collision_thresh is not None:
    engine.collision_thresh = float(args.collision_thresh)
  if args.no_nms:
    engine.nms = False
  if args.no_gripper_filter:
    engine.gripper_filter = False
  timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
  vis_dir = Path(args.vis_dir)

  tcp = joints = kin = None
  workspace_mask = None
  if args.camera is not None:
    rgb, depth, tcp, joints, kin = _capture_live(args, cfg, engine)
    depth_factor = None  # live depth is already metres
    cloud = None
    depth_src = "live"
  else:
    rgb, depth, workspace_mask, depth_factor, cloud = _load_offline(args, cfg, engine)
    depth_src = "cloud" if cloud is not None else ("file" if depth is not None else "synthetic")

  print("\n========== PERCEPTION DIAGNOSTICS ==========")
  print(f"RGB: {None if rgb is None else rgb.shape}   depth: {None if depth is None else depth.shape} ({depth_src})")
  i = engine.intr
  print(f"K: {i.width}x{i.height}  fx={i.fx:.3f} fy={i.fy:.3f} cx={i.cx:.3f} cy={i.cy:.3f}")
  if depth is not None:
    print(f"depth: dtype={depth.dtype} min={np.nanmin(depth)} max={np.nanmax(depth)} factor={depth_factor}")
  if workspace_mask is not None:
    print(f"workspace mask: retained pixels={np.count_nonzero(workspace_mask)}")
  print(
    "gripper filter: "
    + (
      f"PGEA-50-26 gap [{engine.gripper.MIN_GAP_MM}, {engine.gripper.MAX_GAP_MM}] mm, "
      f"depth <= {engine.gripper_max_depth_mm} mm"
      if engine.gripper_filter else "OFF"
    )
  )
  print("============================================")

  result = engine.propose(
    rgb=rgb, depth=depth, cloud=cloud, tcp_pose_mm=tcp, joints=joints, kin=kin,
    top_k=args.top, workspace_mask=workspace_mask, depth_factor_override=depth_factor,
  )

  ex = result.extra
  counts = ""
  if "n_raw" in ex:
    stages = [f"raw={ex['n_raw']}", f"collision-free={ex['n_collision_free']}"]
    if "n_gripper_fit" in ex:
      stages.append(f"pgea-fit={ex['n_gripper_fit']}")
    stages.append(f"nms={ex['n_after_nms']}")
    counts = " -> ".join(stages)
    print(f"[GraspNet] {counts}")

  if rgb is not None and not args.no_visualization:
    import cv2

    vis_dir.mkdir(parents=True, exist_ok=True)
    rgb_path = vis_dir / f"rgb_{timestamp}.png"
    cv2.imwrite(str(rgb_path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    overlay_path = vis_dir / f"grasp_overlay_{timestamp}.png"
    save_grasp_overlay(
      rgb=rgb,
      grasps=result.top(args.top),
      intrinsics=engine.intr,
      output_path=overlay_path,
      top_k=args.top,
      workspace_mask=workspace_mask,
      header=(
        f"{result.backend} | {counts or str(len(result.grasps)) + ' proposals'} | "
        f"top {min(len(result.grasps), args.top)} (red=high, blue=low)"
      ),
    )
    print(f"[GraspNet] RGB input: {rgb_path}")

  print(
    f"backend={result.backend}  grasps={len(result.grasps)}  "
    f"cloud={0 if result.cloud_cam_m is None else len(result.cloud_cam_m)}  depth={depth_src}"
  )
  if result.note:
    print(result.note)
  rows = result.as_dicts(k=args.top, cfg=cfg)
  for n, row in enumerate(rows):
    print(
      f"  {n:2d}  score={row['score']:.3f}  width={row['width_mm']:.1f} mm  depth={row['depth_mm']:.0f} mm  "
      f"g={row.get('gripper_position', 0):.0f}  "
      f"cam={np.array(row['pose_cam_mm_deg'])[:3].round(1).tolist()}"
      + (f"  tcp={np.array(row['pose_tcp_mm_deg'])[:3].round(1).tolist()}" if "pose_tcp_mm_deg" in row else "")
    )
  if args.out:
    out = Path(args.out)
    if out.suffix.lower() != ".json":
      out = out / f"grasp_poses_{timestamp}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    payload = {
      "backend": result.backend,
      "note": result.note,
      "input": "live:" + args.camera if args.camera else "offline",
      "intrinsics": {"width": i.width, "height": i.height, "fx": i.fx, "fy": i.fy, "cx": i.cx, "cy": i.cy},
      "gripper_filter": engine.gripper_filter,
      "counts": {
        k: ex[k] for k in ("n_cloud", "n_raw", "n_collision_free", "n_gripper_fit", "n_after_nms") if k in ex
      },
      "grasp_frame": "rotation columns: X=approach, Y=jaw closing, Z=finger height (GraspNet)",
      "grasps": rows,
    }
    out.write_text(json.dumps(payload, indent=2))
    print(f"wrote {out}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
