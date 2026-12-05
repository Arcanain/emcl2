"""
scan_match_component の単体テスト（pytest）。合成した部屋の地図で確かめる.

CSV：test_data/scan_cost.csv（基本・境界値・同値分割）。結果は test_results_scan_cost.csv。
"""
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from emcl2_gnss_reset.scan_match_component import (  # noqa: E402
    RefineParams, RefineResult, build_distance_field, inlier_ratio, refine_pose, scan_cost,
    scan_to_points)

RES = 0.05
RESULTS_DIR = os.environ.get('TEST_RESULTS_DIR', HERE)


def room_field():
    """20 m × 10 m、原点 (-10, -5)。外周の壁＋非対称な内壁（x=4 の縦壁、y=2 の横壁の一部）."""
    w, h = int(20 / RES), int(10 / RES)
    g = np.zeros((h, w), dtype=np.int16)
    g[0, :] = g[-1, :] = 100
    g[:, 0] = g[:, -1] = 100
    g[int(1 / RES):int(4 / RES), int(14 / RES)] = 100     # x = 4 m、y = -4..-1 m
    g[int(7 / RES), int(2 / RES):int(8 / RES)] = 100      # y = 2 m、x = -8..-2 m
    return build_distance_field(g, RES, -10.0, -5.0, 65, RefineParams().clip)


def synthetic_scan(field, x, y, yaw, n=360, max_range=15.0):
    """距離場から光線を進めてスキャンを作る（壁に当たる距離）."""
    ranges = []
    for i in range(n):
        a = yaw + 2 * math.pi * i / n
        r = 0.0
        while r < max_range:
            px, py = x + r * math.cos(a), y + r * math.sin(a)
            u = int((px - field.origin_x) / field.resolution)
            v = int((py - field.origin_y) / field.resolution)
            if not (0 <= v < field.dist.shape[0] and 0 <= u < field.dist.shape[1]):
                r = math.inf
                break
            if field.dist[v, u] < 0.5 * field.resolution:
                break
            r += 0.5 * field.resolution
        ranges.append(r)
    return ranges


def test_build_distance_field_basic():
    g = np.zeros((10, 10), dtype=np.int16)
    g[5, 5] = 100
    f = build_distance_field(g, 0.1, 0.0, 0.0, 65, 0.5)
    assert f.dist[5, 5] == 0 and abs(f.dist[5, 8] * f.scale - 0.3) <= f.scale and \
        abs(f.dist[0, 0] * f.scale - 0.5) < 1e-9


def test_build_distance_field_threshold_and_empty():
    g = np.full((4, 4), 64, dtype=np.int16)
    f = build_distance_field(g, 0.1, 0.0, 0.0, 65, 0.5)
    assert np.all(np.abs(f.dist * f.scale - 0.5) < 1e-9)   # 64 < 65 は壁でない
    g[1, 1] = 65
    f = build_distance_field(g, 0.1, 0.0, 0.0, 65, 0.5)
    assert f.dist[1, 1] == 0              # 65 は壁


def test_build_distance_field_bands_match_whole():
    """帯ごとに計算しても、帯の境目で値が変わらない（int8 の入力、不明セル -1 を含む）."""
    import emcl2_gnss_reset.scan_match_component as smc
    rng = np.random.default_rng(3)
    g = np.where(rng.random((300, 200)) < 0.01, 100, 0).astype(np.int8)
    g[rng.random((300, 200)) < 0.3] = -1
    whole_band = smc.BAND_ROWS
    try:
        smc.BAND_ROWS = 1000
        ref = build_distance_field(g, 0.05, 0.0, 0.0, 65, 0.5)
        smc.BAND_ROWS = 37
        banded = build_distance_field(g, 0.05, 0.0, 0.0, 65, 0.5)
    finally:
        smc.BAND_ROWS = whole_band
    assert banded.dist.dtype == np.uint8 and np.array_equal(ref.dist, banded.dist)


def test_scan_to_points_filters_and_offsets():
    pts = scan_to_points([1.0, float('inf'), 0.1, 2.0], 0.0, math.pi / 2, 0.3, 10.0,
                         -0.14, 0.0, 0.0, 300)
    assert pts.shape == (2, 2)
    assert np.allclose(pts[0], [0.86, 0.0]) and np.allclose(pts[1], [-0.14, -2.0], atol=1e-9)


def test_scan_to_points_decimates():
    pts = scan_to_points([1.0] * 1000, 0.0, 0.001, 0.3, 10.0, 0.0, 0.0, 0.0, 300)
    assert len(pts) == 300


def test_scan_cost_csv():
    field = room_field()
    pts = scan_to_points(synthetic_scan(field, 0.0, 0.0, 0.0), 0.0, 2 * math.pi / 360, 0.3, 30.0,
                         0.0, 0.0, 0.0, 300)
    rows, ok_all = [], True
    with open(os.path.join(HERE, 'test_data', 'scan_cost.csv')) as f:
        for c in csv.DictReader(f):
            act = scan_cost(field, pts, float(c['x']), float(c['y']), float(c['yaw']))
            exp, tol = float(c['expected']), float(c['tol'])
            ok = abs(act - exp) <= tol
            rows.append([c['case'], c['kind'], exp, act, 'OK' if ok else 'NG'])
            ok_all &= ok
    os.makedirs(RESULTS_DIR, exist_ok=True)
    with open(os.path.join(RESULTS_DIR, 'test_results_scan_cost.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['case', 'kind', 'expected', 'actual', 'result'])
        w.writerows(rows)
    assert ok_all


def test_scan_cost_no_points():
    field = room_field()
    assert scan_cost(field, np.zeros((0, 2)), 0.0, 0.0, 0.0) == field.clip
    assert inlier_ratio(field, np.zeros((0, 2)), 0.0, 0.0, 0.0, 0.1) == 0.0


def test_refine_recovers_offset():
    field = room_field()
    true = (1.0, -1.0, 0.2)
    pts = scan_to_points(synthetic_scan(field, *true), 0.0, 2 * math.pi / 360, 0.3, 30.0,
                         0.0, 0.0, 0.0, 300)
    r = refine_pose(field, pts, true[0] + 1.5, true[1] - 1.0, true[2] + math.radians(8), 4.0, 15.0,
                    1.0, RefineParams())
    assert math.hypot(r.x - true[0], r.y - true[1]) < 0.1
    assert abs(math.degrees(r.yaw - true[2])) < 1.0
    assert r.inlier_ratio > 0.8 and not r.at_edge


def test_refine_edge_detected():
    """正解が探索範囲の外なら、端で見つかる（at_edge）か、正解に届かない."""
    field = room_field()
    true = (-3.0, -2.0, 0.0)
    pts = scan_to_points(synthetic_scan(field, *true), 0.0, 2 * math.pi / 360, 0.3, 30.0,
                         0.0, 0.0, 0.0, 300)
    r = refine_pose(field, pts, true[0] + 2.0, true[1], 0.0, 1.0, 5.0, 1.0, RefineParams())
    assert r.at_edge or math.hypot(r.x - true[0], r.y - true[1]) > 0.5


def test_refine_no_points():
    assert refine_pose(room_field(), np.zeros((0, 2)), 0.0, 0.0, 0.0, 1.0, 5.0, 1.0,
                       RefineParams()) is None


def test_refine_result_checks():
    p = RefineParams()
    good = RefineResult(0, 0, 0, 0.1, 0.2, False, 0.5)
    assert good.is_ok(p) and not good.is_ambiguous(p)
    assert RefineResult(0, 0, 0, 0.17, 0.2, False, 0.5).is_ambiguous(p)      # 0.85 > 0.80
    assert not RefineResult(0, 0, 0, 0.16, 0.2, False, 0.5).is_ambiguous(p)  # 0.80 は境界（曖昧でない）
    assert not RefineResult(0, 0, 0, 0.1, 0.2, True, 0.5).is_ok(p)           # 端
    assert not RefineResult(0, 0, 0, 0.36, 0.9, False, 0.5).is_ok(p)         # cost > max_cost
    assert RefineResult(0, 0, 0, 0.35, 0.9, False, 0.5).is_ok(p)             # cost = max_cost は可
    assert RefineResult(0, 0, 0, 0.1, 0.0, False, 0.5).is_ambiguous(p)       # 2 番目が 0
