"""
GraspNet 3D grasp proposal visualisation.

Projects each GraspProposal's 3D parallel-jaw gripper from the camera frame
onto the original RGB image, using the same gripper geometry as graspnetAPI's
``plot_gripper_pro_max`` (what the official demo renders in Open3D).

GraspNet grasp frame (columns of ``rotation_cam``):
    X: approach direction (palm -> fingertips)
    Y: jaw closing direction (fingers at y = +/- width/2)
    Z: finger height direction

Input:
    RGB image (H,W,3), RGB uint8
    List[GraspProposal]
    Camera intrinsics (fx, fy, cx, cy) -- must be the SAME intrinsics used to
    unproject the depth image into the point cloud.

Output:
    RGB overlay image saved as PNG.
"""

from pathlib import Path

import cv2
import numpy as np

# graspnetAPI.utils.utils.plot_gripper_pro_max constants (metres).
DEPTH_BASE_M = 0.02
TAIL_LENGTH_M = 0.04


def _project(points_cam, intrinsics):
    """
    Project Nx3 camera-frame points into image coordinates.

    Camera convention (OpenCV):
        X: right
        Y: down
        Z: forward
    """
    points_cam = np.asarray(points_cam, dtype=np.float64).reshape(-1, 3)

    z = points_cam[:, 2]

    valid = z > 1e-5

    uv = np.full((len(points_cam), 2), np.nan)

    uv[valid, 0] = (
        intrinsics.fx * points_cam[valid, 0] / z[valid]
        + intrinsics.cx
    )

    uv[valid, 1] = (
        intrinsics.fy * points_cam[valid, 1] / z[valid]
        + intrinsics.cy
    )

    return uv, valid


def _draw_segment(image, p1, p2, color, thickness=2):
    """Draw a projected segment, clipped to the image."""

    if not (np.isfinite(p1).all() and np.isfinite(p2).all()):
        return

    h, w = image.shape[:2]

    p1 = tuple(int(v) for v in np.round(p1))
    p2 = tuple(int(v) for v in np.round(p2))

    ok, q1, q2 = cv2.clipLine((0, 0, w, h), p1, p2)

    if ok:
        cv2.line(image, q1, q2, color, thickness, cv2.LINE_AA)


def score_color_bgr(score):
    """graspnetAPI colouring: red = high score, blue = low score."""
    s = float(np.clip(score, 0.0, 1.0))
    return (int(255 * (1.0 - s)), 0, int(255 * s))  # B, G, R


def gripper_points_local(width, depth):
    """
    Key points of the schematic gripper in the GraspNet grasp frame.

    Matches plot_gripper_pro_max: fingers run along +X from the palm at
    x = -DEPTH_BASE to the fingertips at x = depth, separated along Y by
    `width`; a tail sticks out behind the palm along -X.
    """
    y = width / 2.0
    xb = -DEPTH_BASE_M
    return np.array([
        [xb, -y, 0.0],                  # 0 left finger base
        [depth, -y, 0.0],               # 1 left fingertip
        [xb, y, 0.0],                   # 2 right finger base
        [depth, y, 0.0],                # 3 right fingertip
        [xb, 0.0, 0.0],                 # 4 palm centre
        [xb - TAIL_LENGTH_M, 0.0, 0.0],  # 5 tail end
    ])


GRIPPER_EDGES = [
    (0, 1),  # left finger
    (2, 3),  # right finger
    (0, 2),  # palm
    (4, 5),  # tail (approach axis)
]


def draw_grasp(
    image,
    grasp,
    intrinsics,
    rank=0,
    thickness=2,
    label=True,
):
    """Draw one 3D parallel-jaw grasp proposal onto a BGR image in place."""

    R = np.asarray(grasp.rotation_cam, dtype=np.float64).reshape(3, 3)
    center = np.asarray(grasp.center_cam_m, dtype=np.float64).reshape(3)

    width = float(grasp.width_m)
    depth = float(grasp.depth_m)

    local = gripper_points_local(width, depth)
    points_cam = local @ R.T + center

    uv, valid = _project(points_cam, intrinsics)

    color = score_color_bgr(grasp.score)

    for i, j in GRIPPER_EDGES:
        if valid[i] and valid[j]:
            _draw_segment(image, uv[i], uv[j], color, thickness)

    centre_uv, centre_valid = _project(center, intrinsics)

    if centre_valid[0] and np.isfinite(centre_uv[0]).all():
        p = tuple(int(v) for v in np.round(centre_uv[0]))
        cv2.circle(image, p, 3, color, -1, cv2.LINE_AA)
        if label:
            cv2.putText(
                image,
                f"{rank}",
                (p[0] + 4, p[1] - 4),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )


def _draw_workspace_mask(image, workspace_mask):
    mask = np.asarray(workspace_mask)
    if mask.ndim == 3:
        mask = mask[..., 0]
    if mask.shape[:2] != image.shape[:2]:
        print(
            f"[GraspNet] workspace mask {mask.shape[:2]} != image "
            f"{image.shape[:2]}; not drawn"
        )
        return
    m = (mask > 0).astype(np.uint8)
    # Dim pixels GraspNet never saw, and outline the workspace.
    image[m == 0] = (image[m == 0] * 0.45).astype(np.uint8)
    contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(image, contours, -1, (0, 255, 255), 1, cv2.LINE_AA)


def _check_intrinsics(rgb, intrinsics):
    h, w = rgb.shape[:2]
    iw = getattr(intrinsics, "width", None)
    ih = getattr(intrinsics, "height", None)
    if iw and ih and (int(iw), int(ih)) != (w, h):
        print(
            f"[GraspNet] WARNING: intrinsics are for {int(iw)}x{int(ih)} "
            f"but the image is {w}x{h}; the overlay will be misaligned. "
            f"Use the K that produced the point cloud (e.g. meta.mat)."
        )


def draw_grasps(
    rgb,
    grasps,
    intrinsics,
    top_k=10,
    workspace_mask=None,
    header=None,
    labels=True,
):
    """
    Overlay top-K 3D grasp proposals on an RGB image.

    Returns an RGB uint8 image.
    """

    rgb = np.asarray(rgb)

    if rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError(f"Expected RGB image (H,W,3), got {rgb.shape}")

    if rgb.dtype != np.uint8:
        scale = 255.0 if rgb.max() <= 1.0 else 1.0
        rgb = np.clip(rgb * scale, 0, 255).astype(np.uint8)

    _check_intrinsics(rgb, intrinsics)

    # OpenCV drawing operates on BGR.
    image = cv2.cvtColor(rgb.copy(), cv2.COLOR_RGB2BGR)

    if workspace_mask is not None:
        _draw_workspace_mask(image, workspace_mask)

    ranked = sorted(grasps, key=lambda g: g.score, reverse=True)[:top_k]

    # Draw the weakest first so the best grasps end up on top.
    for rank in range(len(ranked), 0, -1):
        draw_grasp(image, ranked[rank - 1], intrinsics, rank=rank, label=labels)

    text = header or (
        f"GraspNet | {len(grasps)} proposals | "
        f"displaying top {min(len(grasps), top_k)}"
    )
    cv2.putText(
        image, text, (12, 25), cv2.FONT_HERSHEY_SIMPLEX,
        0.55, (0, 0, 0), 4, cv2.LINE_AA,
    )
    cv2.putText(
        image, text, (12, 25), cv2.FONT_HERSHEY_SIMPLEX,
        0.55, (255, 255, 255), 1, cv2.LINE_AA,
    )

    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


def save_grasp_overlay(
    rgb,
    grasps,
    intrinsics,
    output_path,
    top_k=10,
    workspace_mask=None,
    header=None,
    labels=True,
):
    """Generate and save the grasp overlay."""

    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    overlay = draw_grasps(
        rgb,
        grasps,
        intrinsics,
        top_k=top_k,
        workspace_mask=workspace_mask,
        header=header,
        labels=labels,
    )

    success = cv2.imwrite(
        str(output_path),
        cv2.cvtColor(overlay, cv2.COLOR_RGB2BGR),
    )

    if not success:
        raise IOError(f"Could not save grasp overlay: {output_path}")

    print(f"[GraspNet] Visualisation saved: {output_path}")

    return output_path
