"""Numpy ports of graspnet-baseline's post-processing (no open3d / graspnetAPI).

The official demo (third_party/graspnet-baseline/demo.py) does, in order:

  1. ModelFreeCollisionDetector on the *full* masked scene cloud
     (voxel_down_sample 0.01, approach_dist 0.05, collision_thresh 0.01)
  2. GraspGroup.nms()  (translation 0.03 m, rotation 30 deg)
  3. sort_by_score()

Without these the raw network output is dominated by near-duplicate,
colliding grasps that pile up on the highest-scoring surface. These ports
reproduce the reference results without needing open3d or the compiled
grasp_nms extension on the Jetson.

All functions take GraspGroup-style arrays, shape (M, 17):
  [score, width, height, depth, R(9, row-major), t(3), object_id]

GraspNet grasp frame (columns of R, in camera coordinates):
  X: approach direction (from the palm towards the fingertips)
  Y: jaw closing direction (fingers sit at y = +/- width/2)
  Z: finger height / thickness direction
"""

from __future__ import annotations

import numpy as np

# Fixed gripper geometry used by graspnet-baseline's collision detector.
FINGER_WIDTH_M = 0.01
FINGER_LENGTH_M = 0.06


def voxel_down_sample(points: np.ndarray, voxel_size: float) -> np.ndarray:
  """Centroid-per-voxel downsampling, matching open3d's voxel_down_sample."""
  pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
  if pts.shape[0] == 0 or voxel_size <= 0:
    return pts
  min_bound = pts.min(axis=0) - 0.5 * voxel_size
  keys = np.floor((pts - min_bound) / voxel_size).astype(np.int64)
  _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
  inverse = inverse.reshape(-1)
  sums = np.zeros((counts.shape[0], 3), dtype=np.float64)
  np.add.at(sums, inverse, pts)
  return sums / counts[:, None]


def collision_mask(
  grasp_array: np.ndarray,
  scene_points: np.ndarray,
  *,
  voxel_size: float = 0.01,
  approach_dist: float = 0.05,
  collision_thresh: float = 0.01,
  chunk: int = 64,
) -> np.ndarray:
  """True where a grasp collides with the scene (ModelFreeCollisionDetector.detect).

  `scene_points` should be the full masked cloud (not the 20k network sample);
  it is voxel-downsampled here exactly like the reference implementation.
  """
  g = np.asarray(grasp_array, dtype=np.float64).reshape(-1, 17)
  if g.shape[0] == 0:
    return np.zeros(0, dtype=bool)
  scene = voxel_down_sample(scene_points, voxel_size)
  approach_dist = max(approach_dist, FINGER_WIDTH_M)
  fw, fl = FINGER_WIDTH_M, FINGER_LENGTH_M
  out = np.zeros(g.shape[0], dtype=bool)
  for s in range(0, g.shape[0], max(1, int(chunk))):
    blk = g[s:s + chunk]
    R = blk[:, 4:13].reshape(-1, 3, 3)
    T = blk[:, 13:16]
    heights = blk[:, 2:3]
    widths = blk[:, 1:2]
    depths = blk[:, 3:4]
    # Scene points in each grasp frame: (p - t) @ R  ==  R^T (p - t)
    tgt = np.matmul(scene[None, :, :] - T[:, None, :], R)
    x, y, z = tgt[..., 0], tgt[..., 1], tgt[..., 2]

    m_height = (z > -heights / 2) & (z < heights / 2)
    m_finger_x = (x > depths - fl) & (x < depths)
    m_outer_l = y > -(widths / 2 + fw)
    m_inner_l = y < -widths / 2
    m_outer_r = y < (widths / 2 + fw)
    m_inner_r = y > widths / 2
    m_bottom = (x <= depths - fl) & (x > depths - fl - fw)
    m_shift = (x <= depths - fl - fw) & (x > depths - fl - fw - approach_dist)

    left = m_height & m_finger_x & m_outer_l & m_inner_l
    right = m_height & m_finger_x & m_outer_r & m_inner_r
    bottom = m_height & m_outer_l & m_outer_r & m_bottom
    shift = m_height & m_outer_l & m_outer_r & m_shift
    hits = (left | right | bottom | shift).sum(axis=1)

    v3 = voxel_size ** 3
    h, w = heights.reshape(-1), widths.reshape(-1)
    volume = (
      2 * h * fl * fw / v3
      + h * (w + 2 * fw) * fw / v3
      + h * (w + 2 * fw) * approach_dist / v3
    )
    out[s:s + chunk] = hits / (volume + 1e-6) > collision_thresh
  return out


def grasp_nms(
  grasp_array: np.ndarray,
  translation_thresh: float = 0.03,
  rotation_thresh: float = np.deg2rad(30.0),
) -> np.ndarray:
  """Indices kept by greedy grasp NMS (port of grasp_nms / GraspGroup.nms).

  Grasps are visited in descending score order; a grasp is suppressed when a
  kept grasp is closer than `translation_thresh` metres AND its relative
  rotation angle is below `rotation_thresh` radians. Returned indices are in
  descending score order.
  """
  g = np.asarray(grasp_array, dtype=np.float64).reshape(-1, 17)
  n = g.shape[0]
  if n == 0:
    return np.zeros(0, dtype=np.int64)
  order = np.argsort(-g[:, 0], kind="stable")
  t = g[order, 13:16]
  R = g[order, 4:13].reshape(-1, 3, 3)
  alive = np.ones(n, dtype=bool)
  keep = []
  for i in range(n):
    if not alive[i]:
      continue
    keep.append(order[i])
    rest = np.nonzero(alive[i + 1:])[0] + i + 1
    if rest.size == 0:
      break
    dt = np.linalg.norm(t[rest] - t[i], axis=1)
    # trace(R_i R_j^T)
    tr = np.einsum("ab,nab->n", R[i], R[rest])
    ang = np.arccos(np.clip(0.5 * (np.clip(tr, -1.0, 3.0) - 1.0), -1.0, 1.0))
    alive[rest[(dt < translation_thresh) & (ang < rotation_thresh)]] = False
  return np.asarray(keep, dtype=np.int64)
