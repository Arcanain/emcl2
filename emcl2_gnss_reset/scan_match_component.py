"""
スキャンと地図の重なりで姿勢を探す（ROS に依存しない）.

GNSS から出した姿勢は、地図と GNSS の対応（georef）の誤差や誤った fix で 1〜3 m ずれる。
そのまわりで、スキャンの点が地図の壁に最も近くなる姿勢を探して補正する。
重なりの悪さ（cost）は「各点から最寄りの壁までの距離（clip で打ち切り）の平均」[m]。小さいほど良い。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

try:   # OpenCV があれば速い（12501×6174 の地図で scipy 6.7 s → 0.5 s）。無ければ scipy を使う
    import cv2
except ImportError:   # pragma: no cover
    cv2 = None
    from scipy import ndimage

OCC_UNKNOWN = -1


@dataclass
class DistanceField:
    """
    地図の各セルから最寄りの壁までの距離（clip で打ち切り）。行 0 が y = origin_y.

    メモリを減らすため、距離は uint8 で持つ（距離 [m] = dist × scale、scale = clip / DIST_LEVELS）。
    """

    dist: np.ndarray
    scale: float
    resolution: float
    origin_x: float
    origin_y: float
    clip: float


DIST_LEVELS = 250        # uint8 の段数（clip 0.5 m なら 2 mm 刻み）
BAND_ROWS = 512          # 距離場を作るときに一度に計算する行数（一時的な float32 を小さくする）


@dataclass
class RefineParams:
    clip: float = 0.5                     # 壁までの距離の打ち切り [m]
    max_points: int = 300                 # 使うスキャンの点の数の上限（間引き）
    coarse_step_xy: float = 0.2           # 粗い探索の位置の刻み [m]
    fine_step_xy: float = 0.05            # 細かい探索の位置の刻み [m]
    fine_step_yaw_deg: float = 0.25       # 細かい探索の向きの刻み [deg]
    max_cost: float = 0.35                # これより悪ければ補正しない [m]
    ambiguity_dist: float = 1.0           # 2 番目の候補として見る位置の離れ [m]
    ambiguity_yaw_deg: float = 30.0       # 2 番目の候補として見る向きの離れ [deg]
    ambiguity_ratio: float = 0.80         # 最良 / 2 番目 がこれより大きければ曖昧
    edge_margin_xy: float = 0.1           # 探索範囲の端からこれ以内で見つかったら端とみなす [m]
    inlier_dist: float = 0.1              # 当たりとみなす壁までの距離 [m]


@dataclass
class RefineResult:
    x: float
    y: float
    yaw: float
    cost: float
    second_cost: float
    at_edge: bool
    inlier_ratio: float

    def is_ambiguous(self, p: RefineParams, ratio_limit: Optional[float] = None) -> bool:
        """2 番目の候補との比が上限（省略は p.ambiguity_ratio）を超えれば曖昧."""
        limit = p.ambiguity_ratio if ratio_limit is None else ratio_limit
        return self.second_cost <= 0.0 or self.cost / self.second_cost > limit

    def is_ok(self, p: RefineParams, ratio_limit: Optional[float] = None) -> bool:
        return (self.cost <= p.max_cost and not self.at_edge
                and not self.is_ambiguous(p, ratio_limit))


def _distance_rows(free: np.ndarray, resolution: float) -> np.ndarray:
    """壁でないセル（free）から最寄りの壁（free でないセル）までの距離 [m]（float32）."""
    if cv2 is not None:
        # 5×5 マスクの近似（厳密な値との差はセルの 0.2 倍以内）
        d = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_5)
        return d * resolution
    return ndimage.distance_transform_edt(free).astype(np.float32) * resolution


def build_distance_field(grid: np.ndarray, resolution: float, origin_x: float, origin_y: float,
                         occupied_thresh: int, clip: float) -> DistanceField:
    """
    地図（OccupancyGrid）の値（-1, 0..100、行 0 が下）から距離場を作る。不明セルは壁でない扱い.

    行の帯ごとに計算する（帯の上下に clip 分を重ねるので、帯の境目でも同じ値になる）。
    """
    scale = clip / DIST_LEVELS
    h = grid.shape[0]
    dist = np.full(grid.shape, DIST_LEVELS, dtype=np.uint8)
    margin = int(math.ceil(clip / resolution)) + 1
    for r0 in range(0, h, BAND_ROWS):
        r1 = min(h, r0 + BAND_ROWS)
        a, b = max(0, r0 - margin), min(h, r1 + margin)
        occupied = grid[a:b] >= occupied_thresh
        if not occupied.any():
            continue
        d = _distance_rows(~occupied, resolution)[r0 - a:r1 - a]
        dist[r0:r1] = np.minimum(np.rint(d / scale), DIST_LEVELS).astype(np.uint8)
    return DistanceField(dist, scale, resolution, origin_x, origin_y, clip)


def scan_to_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   range_min: float, range_max: float, laser_x: float, laser_y: float,
                   laser_yaw: float, max_points: int) -> np.ndarray:
    """スキャン（LaserScan）を base_link 座標の点 (N, 2) にする。範囲外・非有限は除き、max_points まで等間隔に間引く."""
    r = np.asarray(ranges, dtype=np.float64)
    ang = angle_min + np.arange(len(r)) * angle_increment + laser_yaw
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r, ang = r[ok], ang[ok]
    if len(r) > max_points > 0:
        idx = np.linspace(0, len(r) - 1, max_points).astype(int)
        r, ang = r[idx], ang[idx]
    return np.c_[laser_x + r * np.cos(ang), laser_y + r * np.sin(ang)]


def _lookup(field: DistanceField, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """地図座標の点の、壁までの距離。地図の外は clip."""
    h, w = field.dist.shape
    u = np.floor((xs - field.origin_x) / field.resolution).astype(np.int64)
    v = np.floor((ys - field.origin_y) / field.resolution).astype(np.int64)
    inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    out = np.full(xs.shape, field.clip, dtype=np.float32)
    out[inside] = field.dist[v[inside], u[inside]] * field.scale
    return out


def scan_cost(field: DistanceField, pts: np.ndarray, x: float, y: float, yaw: float) -> float:
    """姿勢 (x, y, yaw) での重なりの悪さ [m]。点が無ければ clip."""
    if len(pts) == 0:
        return field.clip
    c, s = math.cos(yaw), math.sin(yaw)
    xs = x + c * pts[:, 0] - s * pts[:, 1]
    ys = y + s * pts[:, 0] + c * pts[:, 1]
    return float(np.mean(_lookup(field, xs, ys)))


def inlier_ratio(field: DistanceField, pts: np.ndarray, x: float, y: float, yaw: float,
                 inlier_dist: float) -> float:
    """壁から inlier_dist 以内に入る点の割合."""
    if len(pts) == 0:
        return 0.0
    c, s = math.cos(yaw), math.sin(yaw)
    d = _lookup(field, x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1])
    return float(np.mean(d <= inlier_dist))


def _grid_costs(field: DistanceField, pts: np.ndarray, x0: float, y0: float, half_xy: float,
                step_xy: float, yaws: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """位置 (x0, y0) ± half_xy を step_xy 刻み、向き yaws で総当たりした cost [yaw, iy, ix] と位置の刻み."""
    n = int(round(half_xy / step_xy))
    offs = np.arange(-n, n + 1) * step_xy
    costs = np.empty((len(yaws), len(offs), len(offs)), dtype=np.float32)
    gx = x0 + offs[None, :, None]
    gy = y0 + offs[:, None, None]
    for k, th in enumerate(yaws):
        c, s = math.cos(th), math.sin(th)
        px = c * pts[:, 0] - s * pts[:, 1]
        py = s * pts[:, 0] + c * pts[:, 1]
        xs = np.broadcast_to(gx + px[None, None, :], (len(offs), len(offs), len(pts)))
        ys = np.broadcast_to(gy + py[None, None, :], (len(offs), len(offs), len(pts)))
        costs[k] = _lookup(field, xs, ys).mean(axis=2)
    return costs, offs


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def refine_pose(field: DistanceField, pts: np.ndarray, x0: float, y0: float, yaw0: float,
                half_xy: float, half_yaw_deg: float, step_yaw_deg: float,
                p: RefineParams) -> Optional[RefineResult]:
    """
    (x0, y0, yaw0) の ±half_xy・±half_yaw_deg（向きの刻み step_yaw_deg）で、最も重なる姿勢を探す.

    点が無ければ None。
    """
    if len(pts) == 0:
        return None
    n = int(round(half_yaw_deg / step_yaw_deg))
    yaws = yaw0 + np.radians(np.arange(-n, n + 1) * step_yaw_deg)
    yaw_step = math.radians(step_yaw_deg)
    costs, offs = _grid_costs(field, pts, x0, y0, half_xy, p.coarse_step_xy, yaws)
    k, iy, ix = np.unravel_index(int(np.argmin(costs)), costs.shape)
    best = float(costs[k, iy, ix])
    bx, by, byaw = x0 + offs[ix], y0 + offs[iy], float(yaws[k])

    # 2 番目の候補：位置が ambiguity_dist 以上、または向きが ambiguity_yaw_deg 以上離れたもののうち最良
    per_xy = costs.min(axis=0)
    dx = offs[None, :] - offs[ix]
    dy = offs[:, None] - offs[iy]
    far_xy = np.hypot(dx, dy) >= p.ambiguity_dist
    second = float(per_xy[far_xy].min()) if far_xy.any() else math.inf
    per_yaw = costs.reshape(len(yaws), -1).min(axis=1)
    dyaw = np.abs(np.degrees(np.arctan2(np.sin(yaws - byaw), np.cos(yaws - byaw))))
    far_yaw = dyaw >= p.ambiguity_yaw_deg
    if far_yaw.any():
        second = min(second, float(per_yaw[far_yaw].min()))

    # 細かい探索：粗い刻みの ±1 刻みの範囲
    fx, fy, fyaw, fcost = bx, by, byaw, best
    n_xy = int(round(p.coarse_step_xy / p.fine_step_xy))
    n_yaw = int(round(math.degrees(yaw_step) / p.fine_step_yaw_deg))
    fyaws = byaw + np.radians(np.arange(-n_yaw, n_yaw + 1) * p.fine_step_yaw_deg)
    fcosts, foffs = _grid_costs(field, pts, bx, by, n_xy * p.fine_step_xy, p.fine_step_xy, fyaws)
    k2, iy2, ix2 = np.unravel_index(int(np.argmin(fcosts)), fcosts.shape)
    if fcosts[k2, iy2, ix2] < fcost:
        fx, fy = bx + foffs[ix2], by + foffs[iy2]
        fyaw, fcost = float(fyaws[k2]), float(fcosts[k2, iy2, ix2])

    edge = max(abs(fx - x0), abs(fy - y0)) > half_xy - p.edge_margin_xy or \
        abs(math.degrees(_wrap(fyaw - yaw0))) > half_yaw_deg - step_yaw_deg
    return RefineResult(fx, fy, _wrap(fyaw), fcost, second, edge,
                        inlier_ratio(field, pts, fx, fy, fyaw, p.inlier_dist))
