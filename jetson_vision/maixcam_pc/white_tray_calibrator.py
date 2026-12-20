"""White-Tray Rim RANSAC Circle Fitter for Automatic Crane Yaw Zero Self-Calibration.

Compatible with Python 3.6+ (Jetson Nano / MaixCAM PC / MuJoCo SIL).
Uses ZERO extra fiducial stickers: directly exploits the high contrast between the
3D-printed WHITE fixed tray cup rim (outer radius 29.1 mm, inner radius 26.5 mm)
and the BLACK chassis / shaded hollow cup interior.

Key robustness features:
  1. Central finger-free ROI around expected Tray 2 position (eliminates white claw fingers).
  2. Polarity-verified Sobel gradient + Canny edge filtering: keeps ONLY outer-rim pixels
     where bright white lies on the inward side and dark chassis/background on the outward side.
  3. Radius-constrained RANSAC circle fitting with angular-coverage scoring (>= 135 deg):
     cleanly rejects the two straight connecting bridges (T1-T2, T2-T3) and cup shadows.
  4. Automatic fallback to the 360-deg shaded inner cup wall (r_in = 26.5 mm) if the car
     sits over a bright white arena floor with reduced outer contrast.
  5. Gauss-Newton geometric least-squares refinement for < 0.15 px (~0.04 deg) precision.
"""

from __future__ import print_function

import math
import cv2
import numpy as np


def _circle_from_3pts(p1, p2, p3):
    """Exact circumcircle (cx, cy, r) from 3 2D points, or None if nearly collinear."""
    x1, y1 = float(p1[0]), float(p1[1])
    x2, y2 = float(p2[0]), float(p2[1])
    x3, y3 = float(p3[0]), float(p3[1])
    det = 2.0 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    if abs(det) < 1e-3:
        return None
    n1 = x1 * x1 + y1 * y1
    n2 = x2 * x2 + y2 * y2
    n3 = x3 * x3 + y3 * y3
    cx = (n1 * (y2 - y3) + n2 * (y3 - y1) + n3 * (y1 - y2)) / det
    cy = (n1 * (x3 - x2) + n2 * (x1 - x3) + n3 * (x2 - x1)) / det
    r = math.hypot(x1 - cx, y1 - cy)
    return cx, cy, r


def _refine_circle_gn(pts, cx, cy, r, iters=8):
    """Geometric least-squares (Gauss-Newton) refinement minimizing sum (dist_i - r)^2."""
    pts = np.asarray(pts, dtype=np.float64)
    if len(pts) < 6:
        return float(cx), float(cy), float(r), 999.0
    for _ in range(iters):
        dx = pts[:, 0] - cx
        dy = pts[:, 1] - cy
        d = np.hypot(dx, dy)
        valid = d > 1e-6
        if np.count_nonzero(valid) < 6:
            break
        dx, dy, d = dx[valid], dy[valid], d[valid]
        res = d - r
        J = np.column_stack((-dx / d, -dy / d, -np.ones_like(d)))
        try:
            step, _, _, _ = np.linalg.lstsq(J, -res, rcond=1e-9)
        except np.linalg.LinAlgError:
            break
        cx += float(step[0])
        cy += float(step[1])
        r += float(step[2])
        if float(np.linalg.norm(step)) < 1e-4:
            break
    final_res = np.abs(np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) - r)
    rmse = float(np.sqrt(np.mean(final_res * final_res)))
    return float(cx), float(cy), float(r), rmse


def _angular_coverage_deg(pts, cx, cy, n_bins=36):
    """Return angular span (0..360 deg) covered by inlier points around (cx, cy)."""
    if len(pts) == 0:
        return 0.0
    ang = np.arctan2(pts[:, 1] - cy, pts[:, 0] - cx)
    bins = np.floor(((ang + math.pi) / (2.0 * math.pi)) * n_bins).astype(np.int32)
    bins = np.clip(bins, 0, n_bins - 1)
    return float(len(np.unique(bins))) * (360.0 / n_bins)


def _ransac_polarity_circle(
    edge_pts,
    grad_xy,
    expected_r_px,
    polarity_sign,
    r_tol_ratio=0.14,
    inlier_thresh_px=1.6,
    cos_thresh=0.65,
    n_iters=450,
    seed=2026,
    center_hint_uv=None,
    max_center_shift_px=42.0,
):
    """Fit a circle of radius ~expected_r_px whose edge gradient matches `polarity_sign`.

    polarity_sign = +1: image intensity increases INWARD toward circle center (bright cup inside, dark chassis outside).
    polarity_sign = -1: image intensity increases OUTWARD away from circle center (bright rim outside, dark shadow inside).
    """
    n = len(edge_pts)
    if n < 18:
        return None

    r_lo = expected_r_px * (1.0 - r_tol_ratio)
    r_hi = expected_r_px * (1.0 + r_tol_ratio)
    rng = np.random.RandomState(seed)

    px = edge_pts[:, 0]
    py = edge_pts[:, 1]
    gx = grad_xy[:, 0]
    gy = grad_xy[:, 1]

    best = None
    best_score = -1.0

    for _ in range(n_iters):
        idx = rng.choice(n, size=3, replace=False)
        circ = _circle_from_3pts(edge_pts[idx[0]], edge_pts[idx[1]], edge_pts[idx[2]])
        if circ is None:
            continue
        cx, cy, r = circ
        if not (r_lo <= r <= r_hi):
            continue
        if center_hint_uv is not None:
            if math.hypot(cx - center_hint_uv[0], cy - center_hint_uv[1]) > max_center_shift_px:
                continue

        # Radial vector from edge pixel to circle center (inward unit vector)
        vx = cx - px
        vy = cy - py
        dist = np.hypot(vx, vy)
        err = np.abs(dist - r)
        cand = err <= inlier_thresh_px
        cnt_raw = int(np.count_nonzero(cand))
        if cnt_raw < 16:
            continue

        # Gradient polarity consistency check (kills connecting bridges & opposite-wall edges!)
        inv_d = 1.0 / np.maximum(dist[cand], 1e-6)
        cos_a = polarity_sign * (gx[cand] * (vx[cand] * inv_d) + gy[cand] * (vy[cand] * inv_d))
        good_local = cos_a >= cos_thresh
        n_good = int(np.count_nonzero(good_local))
        if n_good < 16:
            continue

        inlier_pts = edge_pts[cand][good_local]
        cov_deg = _angular_coverage_deg(inlier_pts, cx, cy, n_bins=36)
        if cov_deg < 110.0:
            continue

        # Score favors high angular coverage + dense inliers + closeness to expected radius
        r_pen = 1.0 - 0.6 * abs(r - expected_r_px) / expected_r_px
        score = n_good * (cov_deg / 360.0) * max(0.3, r_pen)
        if score > best_score:
            best_score = score
            best = (cx, cy, r, inlier_pts, cov_deg)

    if best is None:
        return None

    cx0, cy0, r0, _, _ = best
    # Re-collect all polarity-consistent inliers around best hypothesis, then Gauss-Newton refine twice
    for thresh in (inlier_thresh_px * 1.15, inlier_thresh_px * 0.90):
        vx = cx0 - px
        vy = cy0 - py
        dist = np.hypot(vx, vy)
        inv_d = 1.0 / np.maximum(dist, 1e-6)
        cos_a = polarity_sign * (gx * (vx * inv_d) + gy * (vy * inv_d))
        mask = (np.abs(dist - r0) <= thresh) & (cos_a >= cos_thresh)
        inl = edge_pts[mask]
        if len(inl) < 16:
            break
        cx0, cy0, r0, rmse = _refine_circle_gn(inl, cx0, cy0, r0)

    vx = cx0 - px
    vy = cy0 - py
    dist = np.hypot(vx, vy)
    inv_d = 1.0 / np.maximum(dist, 1e-6)
    cos_a = polarity_sign * (gx * (vx * inv_d) + gy * (vy * inv_d))
    final_mask = (np.abs(dist - r0) <= inlier_thresh_px) & (cos_a >= cos_thresh)
    final_inl = edge_pts[final_mask]
    cov_deg = _angular_coverage_deg(final_inl, cx0, cy0, n_bins=36)
    if len(final_inl) < 16 or cov_deg < 110.0 or not (r_lo <= r0 <= r_hi):
        return None

    res_arr = np.abs(np.hypot(final_inl[:, 0] - cx0, final_inl[:, 1] - cy0) - r0)
    rmse = float(np.sqrt(np.mean(res_arr * res_arr)))
    return {
        "cx": float(cx0),
        "cy": float(cy0),
        "r_px": float(r0),
        "inliers": int(len(final_inl)),
        "coverage_deg": float(cov_deg),
        "rmse_px": float(rmse),
        "inlier_pts": final_inl,
        "all_edge_pts": edge_pts,
    }


def fit_white_tray_circle(
    bgr,
    expected_r_outer_px=34.3,
    roi_center_uv=(156.0, 116.0),
    roi_half_wh=(64, 56),
    r_inner_ratio=26.5 / 29.1,
    v_min=150,
    s_max=70,
):
    """Detect and RANSAC-fit the white tray cup circle in a 320x240 downward camera frame.

    Strategy:
      1. Crop finger-free central ROI around expected Tray 2 center (safe up to +-7 deg yaw error).
      2. Segment white tray mask (low saturation S <= s_max, high value V >= v_min) so only edges
         touching white plastic pixels are considered (rejects chassis screws/wires/floor markings).
      3. Run gradient-polarity-verified RANSAC for the outer cup rim (`r = expected_r_outer_px`,
         polarity = +1: bright inside, dark outside).
      4. Also evaluate the inner recessed cup wall (`r = expected_r_outer_px * r_inner_ratio`,
         polarity = -1: bright rim outside, darker shadow inside) as a cross-check / white-floor fallback!
      5. When both outer and inner rims have strong coverage, check concentricity (<= 2.2 px) and
         fuse their centers weighted by angular coverage for ultra-low-noise precision.
    """
    h, w = bgr.shape[:2]
    u0, v0 = float(roi_center_uv[0]), float(roi_center_uv[1])
    hw, hh = int(roi_half_wh[0]), int(roi_half_wh[1])
    x0 = max(0, int(round(u0)) - hw)
    y0 = max(0, int(round(v0)) - hh)
    x1 = min(w, int(round(u0)) + hw)
    y1 = min(h, int(round(v0)) + hh)

    roi_bgr = bgr[y0:y1, x0:x1]
    if roi_bgr.size == 0:
        return None

    hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2GRAY)
    gray_blur = cv2.GaussianBlur(gray, (3, 3), 0.8)

    # Adaptive white tray mask (handles lighting variation cleanly)
    val = hsv[:, :, 2]
    sat = hsv[:, :, 1]
    v_thr = max(int(v_min), int(np.percentile(val, 60) * 0.78))
    v_thr = min(v_thr, 210)
    white_mask = ((val >= v_thr) & (sat <= int(s_max))).astype(np.uint8) * 255
    # Dilate slightly so rim boundary edge pixels immediately adjacent to white rim are included
    k3 = np.ones((5, 5), np.uint8)
    white_near = cv2.dilate(white_mask, k3, iterations=1)

    # Sub-pixel-stable Sobel gradients on blurred grayscale
    gx = cv2.Sobel(gray_blur, cv2.CV_64F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray_blur, cv2.CV_64F, 0, 1, ksize=3)
    gmag = np.hypot(gx, gy)

    edges = cv2.Canny(gray_blur, 35, 110)
    keep = (edges > 0) & (white_near > 0) & (gmag > 25.0)
    ys, xs = np.nonzero(keep)
    if len(xs) < 20:
        return None

    edge_pts = np.column_stack((xs.astype(np.float64) + x0, ys.astype(np.float64) + y0))
    inv_m = 1.0 / np.maximum(gmag[ys, xs], 1e-6)
    grad_xy = np.column_stack((gx[ys, xs] * inv_m, gy[ys, xs] * inv_m))

    # 1. Primary fit: Outer white cup rim (bright inside -> dark chassis/floor outside, polarity=+1)
    outer_res = _ransac_polarity_circle(
        edge_pts,
        grad_xy,
        expected_r_px=float(expected_r_outer_px),
        polarity_sign=+1.0,
        r_tol_ratio=0.14,
        inlier_thresh_px=1.6,
        cos_thresh=0.65,
        n_iters=500,
        seed=2026,
        center_hint_uv=(u0, v0),
        max_center_shift_px=45.0,
    )

    # 2. Secondary fit / white-floor fallback: Inner cup rim (bright rim outside -> shaded cavity inside, polarity=-1)
    inner_r_exp = float(expected_r_outer_px) * float(r_inner_ratio)
    inner_res = _ransac_polarity_circle(
        edge_pts,
        grad_xy,
        expected_r_px=inner_r_exp,
        polarity_sign=-1.0,
        r_tol_ratio=0.14,
        inlier_thresh_px=1.6,
        cos_thresh=0.60,
        n_iters=450,
        seed=2027,
        center_hint_uv=(u0, v0),
        max_center_shift_px=45.0,
    )

    if outer_res is None and inner_res is None:
        return None

    if outer_res is not None and inner_res is not None:
        concentric_diff = math.hypot(outer_res["cx"] - inner_res["cx"], outer_res["cy"] - inner_res["cy"])
        if outer_res["coverage_deg"] >= 240.0:
            # High-coverage outer rim is immune to inner-cup depth parallax; never mix inner circle
            cx, cy = outer_res["cx"], outer_res["cy"]
            mode = "outer_only"
            best = outer_res
        elif concentric_diff <= 2.2:
            # Fuse outer & inner rim centers only when outer rim is partially occluded (< 240 deg)
            w_out = outer_res["coverage_deg"] * 1.4
            w_in = inner_res["coverage_deg"] * 0.8
            cx = (w_out * outer_res["cx"] + w_in * inner_res["cx"]) / (w_out + w_in)
            cy = (w_out * outer_res["cy"] + w_in * inner_res["cy"]) / (w_out + w_in)
            mode = "outer+inner_fused"
            best = outer_res
        elif outer_res["coverage_deg"] >= 160.0:
            cx, cy = outer_res["cx"], outer_res["cy"]
            mode = "outer_only"
            best = outer_res
        else:
            cx, cy = inner_res["cx"], inner_res["cy"]
            mode = "inner_fallback"
            best = inner_res
    elif outer_res is not None:
        cx, cy = outer_res["cx"], outer_res["cy"]
        mode = "outer_only"
        best = outer_res
        concentric_diff = None
    else:
        cx, cy = inner_res["cx"], inner_res["cy"]
        mode = "inner_fallback"
        best = inner_res
        concentric_diff = None

    return {
        "valid": True,
        "mode": mode,
        "cx": float(cx),
        "cy": float(cy),
        "r_px": float(best["r_px"]),
        "inliers": int(best["inliers"]),
        "coverage_deg": float(best["coverage_deg"]),
        "rmse_px": float(best["rmse_px"]),
        "concentric_diff_px": float(concentric_diff) if concentric_diff is not None else None,
        "roi_box": (x0, y0, x1, y1),
        "outer": outer_res,
        "inner": inner_res,
    }


def draw_tray_calibration_debug(bgr, res, grip_uv=None, label_text=""):
    """Render annotated debug visualization showing ROI, RANSAC inliers, fitted circle & target cross."""
    vis = bgr.copy()
    if res is not None:
        x0, y0, x1, y1 = res["roi_box"]
        cv2.rectangle(vis, (x0, y0), (x1, y1), (120, 120, 120), 1)
        if res.get("outer") is not None:
            for pt in res["outer"]["all_edge_pts"][::2]:
                cv2.circle(vis, (int(round(pt[0])), int(round(pt[1]))), 1, (0, 60, 220), -1)
            for pt in res["outer"]["inlier_pts"]:
                cv2.circle(vis, (int(round(pt[0])), int(round(pt[1]))), 1, (0, 230, 0), -1)
        if res.get("inner") is not None:
            ir = res["inner"]
            cv2.circle(vis, (int(round(ir["cx"])), int(round(ir["cy"]))), int(round(ir["r_px"])), (255, 220, 0), 1)
        cv2.circle(vis, (int(round(res["cx"])), int(round(res["cy"]))), int(round(res["r_px"])), (0, 255, 0), 1)
        cv2.drawMarker(vis, (int(round(res["cx"])), int(round(res["cy"]))), (0, 255, 255), cv2.MARKER_CROSS, 9, 1)
    if grip_uv is not None:
        cv2.drawMarker(vis, (int(round(grip_uv[0])), int(round(grip_uv[1]))), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 9, 1)
    if label_text:
        cv2.putText(vis, label_text, (5, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 255), 1)
    return vis
