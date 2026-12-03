"""Saurabh's Ramp detector

Input : an (N, 3) point cloud in an APPROXIMATELY ground-aligned frame
        (x forward, y left, z up; roughly level and roughly at ground height).
Output: a RampDetection (front/back poses, incline, width, ...) or None.

Pipeline
--------
1. Crop to a region of interest (or optional lane y-bounds) and thin the cloud
   with a voxel grid.
2. GROUND: estimate the near-field plane with RANSAC, or use fixed z=0 when the
   input frame is already ground-aligned.
3. CANDIDATES: points clearly above that ground (default 3 cm to 1.2 m).
4. RAMP PLANE: RANSAC plane fit on the candidates, but only planes whose tilt is
   in the ramp window (default 5-10 degrees) and whose uphill direction roughly
   faces forward are accepted. Walls and barrel sides are far too steep, barrel
   tops and the ground are too flat, so they never win.
5. VALIDATE: enough inliers, planar (low RMS), big enough, filled in.
6. GEOMETRY: intersect the ramp plane with the ground plane to get the entry
   edge, and report the far end of the visible patch. Poses are returned in the
   INPUT frame, front first, back last (the order ramp_navigate.py expects).

All thresholds live in RampParams. The geometry defaults use the approximate IGVC
specification (12 in rise over an 8 ft surface length, 10 ft width).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class RampParams:
    # Input region
    x_min: float = 0.3  # Ignore points closer than this (m).
    x_max: float = 5.0  # Ignore points farther than this (m).
    y_max: float = 1.8  # Keep points within this distance left or right (m).
    voxel: float = 0.05  # Grid size used to thin the cloud (m).
    max_points: int = 20000  # Maximum points used for fitting.

    # Ground plane
    ground_x_max: float = 2.0  # Use ground points no farther ahead than this (m).
    ground_band: float = 0.5  # Keep points with |z| below this (m).
    ground_tol: float = 0.03  # Maximum distance from the ground plane (m).
    ground_seed_tilt_deg: float = 3.0  # Maximum tilt for initial ground-plane guesses (degrees).
    ground_max_tilt_deg: float = 10.0  # Reject ground fits tilted beyond this (degrees).
    ground_iters: int = 100  # Number of ground-plane guesses to test.
    ground_min_inliers: int = 200  # Minimum points needed to accept the ground fit.
    ground_method: str = "ransac"  # Ground fit: "ransac" or "fixed_z".

    # Ramp plane
    cand_h_min: float = 0.03  # Ignore points closer to the ground than this (m).
    cand_h_max: float = 1.2  # Ignore points higher above ground than this (m).
    tol_base: float = 0.02  # Base distance allowed from the ramp plane (m).
    tol_range_coef: float = 0.0008  # Add this times distance squared to plane tolerance (1/m).
    ramp_iters: int = 300  # Number of ramp-plane guesses to test.

    # Accepted ramp shape
    min_incline_deg: float = 5.0  # Smallest ramp slope to accept (degrees).
    max_incline_deg: float = 10.0  # Largest ramp slope to accept (degrees).
    max_yaw_deg: float = 45.0  # Maximum uphill direction away from forward (degrees).
    min_inliers: int = 150  # Minimum points needed on the ramp plane.
    min_length: float = 1.0  # Minimum visible ramp length (m).
    max_length: float = 2.84  # Maximum visible ramp length (m).
    min_width: float = 2.7  # Minimum ramp width to accept (m).
    max_width: float = 3.35  # Maximum ramp width to accept (m).
    min_rise: float = 0.06  # Minimum visible ramp rise (m).
    max_rise: float = 0.385  # Maximum visible ramp rise (m).
    min_fill: float = 0.5  # Minimum fraction of 25 cm grid cells with points.

    # Repeatability
    seed: int = 0  # Keep fixed for repeatable results.

    def __post_init__(self):
        if self.ground_method not in ("ransac", "fixed_z"):
            raise ValueError("ground_method must be 'ransac' or 'fixed_z'")

        numeric_values = (
            self.x_min, self.x_max, self.y_max, self.voxel, self.max_points,
            self.ground_x_max, self.ground_band, self.ground_tol,
            self.ground_seed_tilt_deg, self.ground_max_tilt_deg,
            self.ground_iters, self.ground_min_inliers, self.cand_h_min,
            self.cand_h_max, self.tol_base, self.tol_range_coef,
            self.ramp_iters, self.min_incline_deg, self.max_incline_deg,
            self.max_yaw_deg, self.min_inliers, self.min_length,
            self.max_length, self.min_width, self.max_width, self.min_rise,
            self.max_rise, self.min_fill, self.seed,
        )
        if not np.isfinite(numeric_values).all():
            raise ValueError("RANSAC parameters must be finite numbers")
        if not (0 <= self.x_min < self.x_max) or self.y_max <= 0:
            raise ValueError("RANSAC ROI bounds must be positive and ordered")
        if self.voxel <= 0 or self.max_points < 3:
            raise ValueError("voxel must be positive and max_points must be at least 3")
        if self.ground_x_max < self.x_min or self.ground_band <= 0 or self.ground_tol <= 0:
            raise ValueError("ground range, band, and tolerance must be valid")
        if not (0 <= self.ground_seed_tilt_deg <= self.ground_max_tilt_deg < 90):
            raise ValueError("ground tilt limits must be ordered between 0 and 90 degrees")
        if self.ground_iters < 1 or self.ground_min_inliers < 3:
            raise ValueError("ground fitting needs positive iterations and at least 3 inliers")
        if not (0 <= self.cand_h_min < self.cand_h_max):
            raise ValueError("candidate height limits must be ordered and non-negative")
        if self.tol_base <= 0 or self.tol_range_coef < 0 or self.ramp_iters < 1:
            raise ValueError("ramp tolerance and iteration settings must be valid")
        if not (0 <= self.min_incline_deg < self.max_incline_deg < 90):
            raise ValueError("ramp incline limits must be ordered between 0 and 90 degrees")
        if not (0 <= self.max_yaw_deg <= 180) or self.min_inliers < 3:
            raise ValueError("ramp yaw must be 0-180 degrees and min_inliers at least 3")
        if not (0 < self.min_length <= self.max_length):
            raise ValueError("ramp length limits must be positive and ordered")
        if not (0 < self.min_width <= self.max_width):
            raise ValueError("ramp width limits must be positive and ordered")
        if not (0 <= self.min_rise <= self.max_rise):
            raise ValueError("ramp rise limits must be non-negative and ordered")
        if not (0 <= self.min_fill <= 1) or self.seed < 0:
            raise ValueError("min_fill must be 0-1 and seed must be non-negative")


@dataclass
class RampDetection:
    front: np.ndarray            # entry edge, centre (input frame)
    back: np.ndarray             # far end of the visible patch, centre (input frame)
    points: np.ndarray           # fitted ramp surface inliers (input frame)
    incline_deg: float           # relative to the estimated ground
    yaw_deg: float               # uphill direction in the input frame
    width: float
    length: float                # along the incline, visible part
    normal: np.ndarray           # ramp normal (input frame)
    n_inliers: int
    rms: float                   # plane residual RMS (m)
    confidence: float            # 0..1, crude
    ground_slope_x_deg: float    # estimated ground slope along x in the input frame
    ground_slope_y_deg: float
    ground_offset: float         # height of the ground plane at x = y = 0 in the input frame


# ------------------------------------------------------------------------ helpers
def voxel_downsample(points: np.ndarray, size: float, max_points: int, rng) -> np.ndarray:
    """Keep one point per voxel. Vectorised: the points are binned by integer coordinates."""
    if len(points) == 0:
        return points
    idx = np.floor(points / size).astype(np.int64)
    idx -= idx.min(axis=0)
    dims = idx.max(axis=0) + 1
    key = (idx[:, 0] * dims[1] + idx[:, 1]) * dims[2] + idx[:, 2]
    _, first = np.unique(key, return_index=True)
    out = points[first]
    if len(out) > max_points:
        out = out[rng.choice(len(out), max_points, replace=False)]
    return out


def fit_plane_svd(pts: np.ndarray):
    """Least-squares plane n.p = d through pts, with n oriented to point up."""
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    n = vt[-1]
    if n[2] < 0:
        n = -n
    return n, float(n @ c)


def ransac_plane(pts, iters, tol, accept, rng):
    """Best plane (n, d) by inlier count. `tol` is a float or a per-point array.
    `accept(n)` rejects candidate planes (e.g. wrong tilt) BEFORE counting inliers."""
    if len(pts) < 3:
        return None
    tol = np.broadcast_to(np.asarray(tol, dtype=np.float64), (len(pts),))
    tri = rng.integers(0, len(pts), size=(iters, 3))
    best, best_count = None, 0
    for a, b, c in tri:
        p0, p1, p2 = pts[a], pts[b], pts[c]
        n = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n = n / norm
        if n[2] < 0:
            n = -n
        if not accept(n):
            continue
        count = int((np.abs((pts - p0) @ n) < tol).sum())
        if count > best_count:
            best_count, best = count, (n, float(p0 @ n))
    if best is None:
        return None
    # refine on the inliers, then recount
    n, d = best
    for _ in range(2):
        inl = np.abs(pts @ n - d) < tol
        if inl.sum() < 3:
            break
        n, d = fit_plane_svd(pts[inl])
    return n, d, np.abs(pts @ n - d) < tol


def rotation_to_z(n: np.ndarray) -> np.ndarray:
    """Smallest rotation that maps the unit vector n onto +z (Rodrigues)."""
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, z)
    c = float(n @ z)
    if c > 1 - 1e-9:
        return np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1.0 + c)


# --------------------------------------------------------------------- the detector
def detect_ramp(
    cloud: np.ndarray,
    p: RampParams | None = None,
    lane_y_bounds: tuple[float, float] | None = None,
) -> RampDetection | None:
    """Detect a ramp, optionally restricting points to lane y-bounds in the input frame."""
    p = p or RampParams()
    if p.ground_method not in ("ransac", "fixed_z"):
        raise ValueError("ground_method must be 'ransac' or 'fixed_z'")
    y_min, y_max = -p.y_max, p.y_max
    if lane_y_bounds is not None:
        lane_bounds = np.asarray(lane_y_bounds, dtype=np.float64)
        if lane_bounds.shape != (2,) or not np.isfinite(lane_bounds).all() or lane_bounds[0] >= lane_bounds[1]:
            raise ValueError("lane_y_bounds must be finite (min_y, max_y) with min_y < max_y")
        y_min, y_max = float(lane_bounds[0]), float(lane_bounds[1])

    rng = np.random.default_rng(p.seed)

    # 1. region of interest + thinning
    pts = np.asarray(cloud, dtype=np.float64)
    pts = pts[np.isfinite(pts).all(axis=1)]
    keep = (pts[:, 0] >= p.x_min) & (pts[:, 0] <= p.x_max)
    keep &= (pts[:, 1] >= y_min) & (pts[:, 1] <= y_max)
    pts = pts[keep]
    pts = voxel_downsample(pts, p.voxel, p.max_points, rng)
    min_input_points = p.ground_min_inliers if p.ground_method == "ransac" else p.min_inliers
    if len(pts) < min_input_points:
        return None

    # 2. ground plane from the near field -> shift/rotate so that it becomes z = 0
    if p.ground_method == "ransac":
        near = pts[(pts[:, 0] <= p.ground_x_max) & (np.abs(pts[:, 2]) < p.ground_band)]
        cos_seed = np.cos(np.radians(p.ground_seed_tilt_deg))
        g = ransac_plane(near, p.ground_iters, p.ground_tol, lambda n: n[2] >= cos_seed, rng)
        if g is None:
            return None
        n_g, d_g, g_inl = g
        if g_inl.sum() < p.ground_min_inliers:
            return None
        if n_g[2] < np.cos(np.radians(p.ground_max_tilt_deg)):
            return None                      # frame error too large to trust
        R = rotation_to_z(n_g)
        p0 = d_g * n_g                       # a point on the ground plane
    else:
        n_g = np.array([0.0, 0.0, 1.0])
        d_g = 0.0
        R = np.eye(3)
        p0 = np.zeros(3)
    q = (pts - p0) @ R.T                 # corrected frame: ground is z = 0

    # 3. candidates: clearly above the ground
    cand = q[(q[:, 2] >= p.cand_h_min) & (q[:, 2] <= p.cand_h_max)]
    if len(cand) < p.min_inliers:
        return None

    # 4. ramp plane: tilt window and forward-facing uphill direction
    cos_hi = np.cos(np.radians(p.min_incline_deg))
    cos_lo = np.cos(np.radians(p.max_incline_deg))
    max_yaw = np.radians(p.max_yaw_deg)

    def accept(n):
        if not (cos_lo <= n[2] <= cos_hi):
            return False
        up = -n[:2]                      # uphill direction (horizontal)
        return abs(np.arctan2(up[1], up[0])) <= max_yaw

    tol = p.tol_base + p.tol_range_coef * cand[:, 0] ** 2
    r = ransac_plane(cand, p.ramp_iters, tol, accept, rng)
    if r is None:
        return None
    n_r, d_r, inl_mask = r
    if not accept(n_r):
        return None
    inl = cand[inl_mask]
    if len(inl) < p.min_inliers:
        return None

    # 5. geometry in the corrected frame
    n_xy = np.linalg.norm(n_r[:2])
    u = -n_r[:2] / n_xy                  # unit uphill direction (xy)
    lat = np.array([-u[1], u[0]])
    phi = np.arccos(n_r[2])              # incline angle
    s = inl[:, :2] @ u                   # horizontal coordinate along uphill
    t = inl[:, :2] @ lat                 # lateral coordinate
    s_lo, s_hi = np.percentile(s, [2, 98])
    t_lo, t_hi = np.percentile(t, [2, 98])
    s_edge = -d_r / n_xy                 # where the plane crosses z = 0 (entry edge)
    length = (s_hi - s_lo) / np.cos(phi)
    width = t_hi - t_lo
    rise = (s_hi - s_edge) * np.tan(phi)
    rms = float(np.sqrt(np.mean((inl @ n_r - d_r) ** 2)))

    # fill ratio: occupied 0.25 m cells inside the patch's bounding rectangle
    ns, nt = max(1, int(np.ceil((s_hi - s_lo) / 0.25))), max(1, int(np.ceil((t_hi - t_lo) / 0.25)))
    hist, _, _ = np.histogram2d(s, t, bins=[ns, nt], range=[[s_lo, s_hi], [t_lo, t_hi]])
    fill = float((hist > 0).mean())

    if not (p.min_length <= length <= p.max_length):
        return None
    if not (p.min_width <= width <= p.max_width):
        return None
    if not (p.min_rise <= rise <= p.max_rise) or fill < p.min_fill:
        return None

    # 6. poses, mapped back to the INPUT frame (front first, back last)
    t_mid = 0.5 * (t_lo + t_hi)
    front_c = np.array([*(s_edge * u + t_mid * lat), 0.0])
    back_c = np.array([*(s_hi * u + t_mid * lat), (s_hi - s_edge) * np.tan(phi)])
    to_input = lambda v: R.T @ v + p0
    front, back = to_input(front_c), to_input(back_c)
    surface_points = inl @ R + p0
    normal = R.T @ n_r
    yaw = float(np.degrees(np.arctan2(back[1] - front[1], back[0] - front[0])))
    conf = float(min(1.0, len(inl) / (4 * p.min_inliers)) * max(0.0, 1.0 - rms / 0.05))

    return RampDetection(
        front=front, back=back,
        points=surface_points,
        incline_deg=float(np.degrees(phi)), yaw_deg=yaw,
        width=float(width), length=float(length), normal=normal,
        n_inliers=int(len(inl)), rms=rms, confidence=conf,
        ground_slope_x_deg=float(np.degrees(np.arctan(-n_g[0] / n_g[2]))),
        ground_slope_y_deg=float(np.degrees(np.arctan(-n_g[1] / n_g[2]))),
        ground_offset=float(d_g / n_g[2]),
    )