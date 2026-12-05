"""
gnss_reset_component の単体テスト（pytest）。関数ごとに test_data/<関数名>.csv（基本・境界値・同値分割）.

実行すると test_results_<関数名>.csv（期待値・実測値・OK/NG）を書く（書く先は環境変数 TEST_RESULTS_DIR、無ければ test/）。
シナリオ（update_gnss の流れ）はコードで書く。
"""
import csv
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from emcl2_gnss_reset.gnss_reset_component import (  # noqa: E402
    REASON_MOVING_TRACK, REASON_SEARCH_WIDE, REASON_STOPPED, CorrectionRequest, Georef,
    GnssResetComponent, GnssResetParams, antenna_to_base, compose_odom_delta, decide_correction,
    enu_to_map, is_gnss_trusted, ll_to_enu, wrap_angle)
from emcl2_gnss_reset.scan_match_component import RefineParams, RefineResult  # noqa: E402

TOL = 1e-6
RESULTS_DIR = os.environ.get('TEST_RESULTS_DIR', HERE)


def load_cases(name):
    with open(os.path.join(HERE, 'test_data', f'{name}.csv')) as f:
        return list(csv.DictReader(f))


def check(name, func):
    rows, ok_all = [], True
    for c in load_cases(name):
        exp, act, ok = func(c)
        rows.append([c['case'], c['kind'], exp, act, 'OK' if ok else 'NG'])
        ok_all &= ok
    os.makedirs(RESULTS_DIR, exist_ok=True)
    with open(os.path.join(RESULTS_DIR, f'test_results_{name}.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['case', 'kind', 'expected', 'actual', 'result'])
        w.writerows(rows)
    assert ok_all, f'{name}: NG あり（test_results_{name}.csv）'


def test_wrap_angle():
    def f(c):
        act = wrap_angle(float(c['a']))
        exp = float(c['expected'])
        return exp, act, abs(act - exp) < TOL
    check('wrap_angle', f)


def test_ll_to_enu():
    def f(c):
        e, n = ll_to_enu(float(c['lat']), float(c['lon']), float(c['lat0']), float(c['lon0']))
        exp = (float(c['expected_e']), float(c['expected_n']))
        tol = float(c['tol'])
        return exp, (e, n), abs(e - exp[0]) < tol and abs(n - exp[1]) < tol
    check('ll_to_enu', f)


def test_enu_to_map():
    def f(c):
        g = Georef(float(c['theta']), float(c['tx']), float(c['ty']), 0.0, 0.0, 0.0, 0.0)
        x, y = enu_to_map(float(c['e']), float(c['n']), g)
        exp = (float(c['expected_x']), float(c['expected_y']))
        return exp, (x, y), abs(x - exp[0]) < TOL and abs(y - exp[1]) < TOL
    check('enu_to_map', f)


def test_antenna_to_base():
    def f(c):
        g = Georef(0.0, 0.0, 0.0, float(c['lever_x']), float(c['lever_y']), 0.0, 0.0)
        x, y = antenna_to_base(float(c['ax']), float(c['ay']), float(c['yaw']), g)
        exp = (float(c['expected_x']), float(c['expected_y']))
        return exp, (x, y), abs(x - exp[0]) < TOL and abs(y - exp[1]) < TOL
    check('antenna_to_base', f)


def test_is_gnss_trusted():
    def f(c):
        act = is_gnss_trusted(int(c['carr_soln']), float(c['h_acc']), GnssResetParams())
        exp = bool(int(c['expected']))
        return exp, act, act == exp
    check('is_gnss_trusted', f)


def test_compose_odom_delta():
    def f(c):
        v = {k: float(c[k]) for k in c if k not in ('case', 'kind')}
        act = compose_odom_delta((v['px'], v['py'], v['pyaw']), (v['ox0'], v['oy0'], v['oyaw0']),
                                 (v['ox1'], v['oy1'], v['oyaw1']))
        exp = (v['expected_x'], v['expected_y'], v['expected_yaw'])
        ok = all(abs(a - e) < TOL for a, e in zip(act[:2], exp[:2])) and \
            abs(wrap_angle(act[2] - exp[2])) < TOL
        return exp, act, ok
    check('compose_odom_delta', f)


def test_decide_correction():
    p, rp = GnssResetParams(), RefineParams()

    def f(c):
        v = {k: float(c[k]) for k in c if k not in ('case', 'kind', 'expected_why')}
        refined = None
        if v['has_refined']:
            refined = RefineResult(v['ref_x'], v['ref_y'], v['ref_yaw'], v['ref_cost'],
                                   v['second_cost'], bool(v['at_edge']), 0.5)
        req = CorrectionRequest(0.0, 9.0, 0.0, 0.0, p.refine_xy, p.refine_yaw_deg,
                                p.refine_step_yaw_deg, bool(v['yaw_known']), 'test',
                                v['req_dist'], 0.02)
        d = decide_correction(req, refined, v['cur_cost'], v['gnss_cost'],
                              (v['cur_x'], v['cur_y'], v['cur_yaw']), p, rp)
        exp = (bool(v['expected_publish']), c['expected_why'])
        return exp, (d.publish, d.why), (d.publish, d.why) == exp
    check('decide_correction', f)


# ---- シナリオ（update_gnss の流れ）----
LAT0, LON0 = 36.0, 140.0
G = Georef(0.0, 0.0, 0.0, 0.0, 0.0, LAT0, LON0)   # 地図 = ENU、アンテナ = base_link
M_PER_DEG_LAT = math.radians(1.0) * 6378137.0
GNSS_DT = 0.2


def latlon(x: float, y: float):
    return LAT0 + y / M_PER_DEG_LAT, LON0 + x / (M_PER_DEG_LAT * math.cos(math.radians(LAT0)))


def feed(comp, t, gx, gy, mcl, odom, v=0.0, w=0.0, carr=2, hacc=0.02):
    comp.update_odom(t, odom[0], odom[1], odom[2], v, w)
    comp.update_mcl(t, *mcl)
    return comp.update_gnss(t, *latlon(gx, gy), carr, hacc)


def run_still(comp, t0, t1, gx, gy, mcl, carr=2):
    """止まったまま GNSS を流し、最初に出た依頼を返す."""
    t = t0
    while t <= t1 + 1e-9:
        r = feed(comp, t, gx, gy, mcl, (0.0, 0.0, 0.0), carr=carr)
        if r is not None:
            return r
        t += GNSS_DT
    return None


def test_close_no_request():
    comp = GnssResetComponent(G, GnssResetParams())
    assert run_still(comp, 0.0, 20.0, 1.0, 0.0, (0.0, 0.0, 0.0)) is None   # 1 m < reset_dist


def test_far_still_search_wide_after_hold():
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    r = run_still(comp, 0.0, 20.0, 5.0, 0.0, (0.0, 0.0, 0.3))
    assert r is not None and r.reason == REASON_SEARCH_WIDE and not r.yaw_known
    assert r.t >= p.reset_hold_sec - 1e-9
    assert abs(r.yaw - 0.3) < TOL and r.yaw_range_deg == p.search_wide_yaw_deg
    assert abs(r.x - 5.0) < 1e-3 and abs(r.y) < 1e-3


def test_short_float_gap_keeps_counting():
    """RTK fixed が untrusted_gap_sec より短く途切れても、離れた状態を数え続ける."""
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    t, r = 0.0, None
    while t < 20.0 and r is None:
        carr = 1 if 1.0 <= t % 2.0 < 1.4 else 2      # 2 秒ごとに 0.4 秒 float
        r = feed(comp, t, 5.0, 0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), carr=carr)
        t += GNSS_DT
    assert r is not None and r.t < p.reset_hold_sec + 2.0


def test_long_float_gap_restarts_count():
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    assert run_still(comp, 0.0, p.reset_hold_sec - 1.0, 5.0, 0.0, (0.0, 0.0, 0.0)) is None
    t_gap_end = p.reset_hold_sec - 1.0 + p.untrusted_gap_sec + 1.0
    r = run_still(comp, t_gap_end, t_gap_end + 20.0, 5.0, 0.0, (0.0, 0.0, 0.0))
    assert r is not None and r.t >= t_gap_end + p.reset_hold_sec - 1e-9


def test_float_never_requests():
    comp = GnssResetComponent(G, GnssResetParams())
    assert run_still(comp, 0.0, 20.0, 5.0, 0.0, (0.0, 0.0, 0.0), carr=1) is None


def test_jump_waits_longer():
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    r = run_still(comp, 0.0, 30.0, 15.0, 0.0, (0.0, 0.0, 0.0))
    assert r is not None and r.t >= p.max_jump_hold_sec - 1e-9


def test_inconsistent_gnss_jump_blocked():
    """止まっているのに RTK が跳んだ直後（consistency_sec 以内）は依頼しない."""
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    t = 0.0
    while t < 10.0:
        feed(comp, t, 0.5, 0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        t += GNSS_DT
    r = None
    t_jump = t
    while t < t_jump + p.consistency_sec - GNSS_DT:
        r = r or feed(comp, t, 5.0, 0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        t += GNSS_DT
    assert r is None


def test_retry_and_cooldown():
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    r = run_still(comp, 0.0, 20.0, 5.0, 0.0, (0.0, 0.0, 0.0))
    assert r is not None
    assert run_still(comp, r.t + GNSS_DT, r.t + 30.0, 5.0, 0.0, (0.0, 0.0, 0.0)) is None  # 結果待ち
    comp.finish(r.t, published=False)
    r2 = run_still(comp, r.t + GNSS_DT, r.t + 30.0, 5.0, 0.0, (0.0, 0.0, 0.0))
    assert r2 is not None and r2.t >= r.t + p.retry_sec - 1e-9
    comp.finish(r2.t, published=True)
    r3 = run_still(comp, r2.t + GNSS_DT, r2.t + 40.0, 5.0, 0.0, (0.0, 0.0, 0.0))
    assert r3 is not None and r3.t >= r2.t + p.cooldown_sec - 1e-9
    assert comp.n_published == 1 and comp.n_rejected == 1


def test_cancel_retries_next_gnss():
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    r = run_still(comp, 0.0, 20.0, 5.0, 0.0, (0.0, 0.0, 0.0))
    assert r is not None
    comp.cancel()
    r2 = run_still(comp, r.t + GNSS_DT, r.t + 1.0, 5.0, 0.0, (0.0, 0.0, 0.0))
    assert r2 is not None and r2.t <= r.t + GNSS_DT + 1e-9


def test_moving_track_heading():
    """東へ 1 m/s で走り、mcl が 5 m 北にずれている → RTK の軌跡から向き 0 で依頼."""
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    r, t = None, 0.0
    while t < 20.0 and r is None:
        x = t * 1.0
        r = feed(comp, t, x, 0.0, (x, 5.0, 0.0), (x, 0.0, 0.0), v=1.0)
        t += GNSS_DT
    assert r is not None and r.reason == REASON_MOVING_TRACK and r.yaw_known
    assert abs(r.yaw) < math.radians(0.5) and abs(r.y) < 1e-3


def test_stopped_uses_anchor():
    """合っている状態で走ってから止まり、その後 mcl がずれた → 覚えた向きで依頼."""
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    t = 0.0
    while t < 5.0:
        x = t
        feed(comp, t, x, 0.0, (x, 0.0, 0.2), (x, 0.0, 0.0), v=1.0)
        t += GNSS_DT
    r = None
    t_stop = t
    while t < t_stop + 20.0 and r is None:
        r = feed(comp, t, 5.0, 0.0, (5.0, 6.0, 0.9), (5.0, 0.0, 0.0))
        t += GNSS_DT
    assert r is not None and r.reason == REASON_STOPPED and abs(r.yaw - 0.2) < 1e-6


def test_stale_mcl_no_request():
    p = GnssResetParams()
    comp = GnssResetComponent(G, p)
    comp.update_mcl(0.0, 0.0, 0.0, 0.0)
    t, r = 0.0, None
    while t < 20.0:
        comp.update_odom(t, 0.0, 0.0, 0.0, 0.0, 0.0)
        r = r or comp.update_gnss(t, *latlon(5.0, 0.0), 2, 0.02)
        t += GNSS_DT
    assert r is None
