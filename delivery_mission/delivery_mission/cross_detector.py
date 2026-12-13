"""Markerless detection of the landing crosses in the drone's downward camera.

No fiducial, no ID: a target is found by colour and shape only. The white cross is on
the KUKA table, the green one on the drone's start station.

  1. colour: keep white pixels (low saturation, high value) or green pixels (hue band,
     saturated) and clean the mask
  2. contours: every external blob that does not touch the image border is a candidate
  3. metric back-projection: the blob outline is intersected, ray by ray, with the
     table plane z = plane_z, using the camera pose from the odometry. The shape tests
     below are therefore done in metres on the table, independent of the flight height
     and of a small tilt of the drone
  4. shape tests (a plus sign with arm length L and arm width w):
       span         diameter of the minimum enclosing circle ~ sqrt(L^2 + w^2)
       area         2 L w - w^2
       solidity     area / convex hull area = (2 L w - w^2) / (L^2 - (L - w)^2 / 2)
                    (0.63 for L = 0.30, w = 0.08: a square gives 1, a bar about 1)
       symmetry     the area centroid is at the centre of that circle (rejects an L,
                    a T and other non-symmetric white shapes)
  5. the candidate closest to the ideal cross wins; its area centroid on the plane is
     the target position (world frame)

The functions here only use numpy and OpenCV, so they can be tested without ROS.
"""

import math

import cv2
import numpy as np

# Optical frame (x right, y down, z forward) -> base_link of the quadcopter, for the
# camera looking straight down: optical z -> -base z, optical x -> -base y,
# optical y -> -base x (see quadcopter_macro.xacro, camera_optical_joint).
R_BASE_OPTICAL = np.array([[0.0, -1.0, 0.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, 0.0, -1.0]])


def expected_shape(arm_length, arm_width):
    area = 2.0 * arm_length * arm_width - arm_width ** 2
    hull = arm_length ** 2 - 0.5 * (arm_length - arm_width) ** 2
    return area, area / hull


def color_mask(rgb, color="white", max_saturation=50, min_value=190):
    """white: S <= max_saturation, V >= min_value. green: 35 <= H <= 85 (OpenCV 0-180),
    S >= 100, V >= 60."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    if color == "green":
        mask = cv2.inRange(hsv, np.array([35, 100, 60]), np.array([85, 255, 255]))
    else:
        mask = cv2.inRange(hsv, np.array([0, 0, int(min_value)]),
                           np.array([180, int(max_saturation), 255]))
    kernel = np.ones((3, 3), dtype=np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def pixels_to_plane(pixels, K, cam_center, R_world_optical, plane_z):
    """Intersect the rays through pixels (N x 2) with the plane z = plane_z (world)."""
    pixels = np.asarray(pixels, dtype=float).reshape(-1, 2)
    rays = np.linalg.solve(K, np.vstack([pixels.T, np.ones(len(pixels))]))  # 3 x N
    rays_w = R_world_optical @ rays
    dz = rays_w[2]
    if np.any(dz > -1e-6):  # a ray that does not point down never meets the table
        return None
    s = (plane_z - cam_center[2]) / dz
    if np.any(s <= 0.0):
        return None
    return (cam_center[:, None] + rays_w * s).T  # N x 3


def plus_iou(xy, centroid, arm_length, arm_width, cell=0.005):
    """Best overlap (intersection / union, over the yaw) of a blob outline on the plane
    with the ideal plus sign placed on its centroid. 1 = perfect cross."""
    n = int(math.ceil(1.5 * arm_length / cell))
    to_px = lambda p: np.round((p / cell) + n / 2.0).astype(np.int32)  # noqa: E731
    blob = np.zeros((n, n), np.uint8)
    cv2.fillPoly(blob, [to_px(np.asarray(xy) - centroid)], 1)
    a, w = arm_length / 2.0, arm_width / 2.0
    bar = np.array([[-a, -w], [a, -w], [a, w], [-a, w]])
    best = 0.0
    for deg in range(0, 90, 5):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        rot = np.array([[c, s], [-s, c]])
        ideal = np.zeros_like(blob)
        cv2.fillPoly(ideal, [to_px(bar @ rot)], 1)
        cv2.fillPoly(ideal, [to_px(bar[:, ::-1] @ rot)], 1)
        best = max(best, float((blob & ideal).sum()) / float((blob | ideal).sum()))
    return best


def detect_cross(rgb, K, cam_center, R_world_optical, plane_z, arm_length=0.30,
                 arm_width=0.08, max_saturation=50, min_value=190, min_area_px=40,
                 size_tolerance=0.3, solidity_tolerance=0.15, max_asymmetry=0.1,
                 color="white", min_iou=0.6):
    """Return (best, candidates). best is None or a dict with keys
    position (world xyz), contour (pixels), span, area, solidity, score."""
    mask = color_mask(rgb, color, max_saturation, min_value)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    height, width = mask.shape
    exp_area, exp_solidity = expected_shape(arm_length, arm_width)
    exp_span = math.hypot(arm_length, arm_width)
    best = None
    candidates = []
    for contour in contours:
        if cv2.contourArea(contour) < min_area_px:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if x <= 1 or y <= 1 or x + w >= width - 1 or y + h >= height - 1:
            continue  # partly outside the image: the shape can't be checked
        world = pixels_to_plane(contour.reshape(-1, 2) + 0.5, K, cam_center,
                                R_world_optical, plane_z)
        if world is None:
            continue
        xy = world[:, :2].astype(np.float32)
        moments = cv2.moments(xy)
        area = abs(moments["m00"])
        if area <= 1e-6:
            continue
        hull_area = cv2.contourArea(cv2.convexHull(xy))
        solidity = area / hull_area if hull_area > 0 else 0.0
        (ccx, ccy), radius = cv2.minEnclosingCircle(xy)
        span = 2.0 * radius
        centroid = np.array([moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]])
        asymmetry = float(np.hypot(centroid[0] - ccx, centroid[1] - ccy)) / max(span, 1e-6)
        info = {
            "contour": contour, "span": span, "area": area, "solidity": solidity,
            "asymmetry": asymmetry,
        }
        candidates.append(info)
        if not (abs(span / exp_span - 1.0) < size_tolerance
                and abs(area / exp_area - 1.0) < 2.0 * size_tolerance
                and abs(solidity - exp_solidity) < solidity_tolerance
                and asymmetry < max_asymmetry):
            continue
        info["iou"] = plus_iou(xy, centroid, arm_length, arm_width)
        if info["iou"] < min_iou:
            continue
        score = (abs(solidity - exp_solidity) / exp_solidity + abs(area / exp_area - 1.0)
                 + abs(span / exp_span - 1.0) + asymmetry)
        info.update(position=np.array([centroid[0], centroid[1], plane_z]),
                    score=score)
        if best is None or score < best["score"]:
            best = info
    return best, candidates
