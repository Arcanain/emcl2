"""
RTK fixed のときに、ずれた自己位置を直すかどうかの判断（ROS に依存しない）.

流れ（GNSS を 1 つ受け取るごと）：
1. RTK fixed（hAcc が小さい）か
2. RTK とオドメトリの移動量が合っているか（誤った fix を除く）
3. 地図座標に直す（georef ＋ アンテナ位置）
4. emcl2 の推定との距離が reset_dist を超えた状態が reset_hold_sec 続いたか
5. 向きと探索範囲を決める
走行中：RTK の軌跡から。停止中：最後に合っていたときの向き＋オドメトリの回転から（どちらも ±refine_yaw_deg）。
停止中で向きの手がかりが無いとき（起動直後など）：今の推定の向きの ±search_wide_yaw_deg を、
アンテナ位置を中心に ±search_wide_xy で探す（全周は探さない。まっすぐな区間で反対向きに合うため）。
→ 補正の依頼（CorrectionRequest）を返す。node はスキャンで補正して decide_correction() で採否を決める。
時刻はすべて引数で受け取る（component の中で時計を読まない）。

座標の対応（georef）：アンテナの ENU 位置 E = R(theta) (p + R(yaw) lever) + t
p：地図での base_link の位置、yaw：地図での向き、lever：base_link から見たアンテナの位置
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

from .scan_match_component import RefineParams, RefineResult

EARTH_RADIUS_M = 6378137.0
CARR_SOLN_FLOAT = 1
CARR_SOLN_FIXED = 2

REASON_MOVING_TRACK = 'moving_track'
REASON_STOPPED = 'stopped'
REASON_SEARCH_WIDE = 'search_wide'


@dataclass
class Georef:
    theta: float      # ENU から見た地図の回転 [rad]
    tx: float         # 並進 [m]（ENU）
    ty: float
    lever_x: float    # base_link から見たアンテナの位置 [m]
    lever_y: float
    lat0: float       # ENU の原点 [deg]
    lon0: float


@dataclass
class GnssResetParams:
    reset_dist: float = 2.0          # これより離れたら補正の候補 [m]
    reset_hold_sec: float = 3.0      # 離れた状態がこれだけ続いたら補正を試す [s]
    max_jump: float = 10.0           # これより大きな補正は慎重にする [m]
    max_jump_hold_sec: float = 3.0   # max_jump を超えるときの待ち時間 [s]（誤った fix は移動量の一致とスキャンで除く）
    untrusted_gap_sec: float = 2.0   # RTK fixed が途切れても、これより短ければ離れた状態を数え続ける [s]
    agree_dist: float = 3.0          # これより近ければ mcl と RTK が合っている [m]（向きを覚える）
    hacc_max: float = 0.05           # RTK fixed として信じる hAcc の上限 [m]
    min_speed: float = 0.3           # 走行中とみなす最低の速さ [m/s]
    track_min_dist: float = 2.0      # RTK の軌跡から向きを出すのに必要な移動距離 [m]
    track_window_sec: float = 10.0   # その軌跡を探す時間の幅 [s]
    track_max_turn_deg: float = 3.0  # そのあいだのオドメトリの旋回の上限 [deg]
    stop_speed: float = 0.02         # これより遅ければ止まっている [m/s]
    stop_turn_rate_deg: float = 0.6  # これより旋回が遅ければ止まっている [deg/s]
    consistency_sec: float = 2.0     # RTK とオドメトリの移動量を比べる時間 [s]
    consistency_tol: float = 0.3     # その差の上限 [m]
    cooldown_sec: float = 10.0       # 補正を出したあと、次を試さない時間 [s]
    retry_sec: float = 10.0          # 補正を見送ったあと、次を試さない時間 [s]
    mcl_timeout_sec: float = 1.0     # mcl の推定がこれより古ければ判断しない [s]
    odom_timeout_sec: float = 1.0    # オドメトリがこれより古ければ判断しない [s]
    refine_xy: float = 4.0           # 向きが分かるときの補正の探索範囲 ±[m]
    refine_yaw_deg: float = 15.0     # 同じく向き ±[deg]
    refine_step_yaw_deg: float = 1.0  # 同じく向きの刻み [deg]
    search_wide_xy: float = 3.0      # 向きの手がかりが無いときの位置の探索範囲 ±[m]（アンテナ位置が中心）
    search_wide_yaw_deg: float = 60.0  # 同じく、今の推定の向きからの探索範囲 ±[deg]
    search_wide_step_yaw_deg: float = 2.0  # 同じく向きの刻み [deg]
    improve_margin: float = 0.02     # 今の推定よりこれだけ cost が良いときだけ直す [m]
    min_correction_xy: float = 0.5   # 直す最小の位置の差 [m]
    min_correction_yaw_deg: float = 3.0  # 直す最小の向きの差 [deg]
    fallback_min_dist: float = 8.0   # これ以上離れていれば見失っているとみなす [m]（判定を緩め、GNSS の姿勢でも直す）
    lost_ambiguity_ratio: float = 0.90  # 見失っているときの曖昧さの比の上限（ふだんは scan_match.ambiguity_ratio）
    fallback_cost_tol: float = 0.02  # GNSS の姿勢で直すのは、その cost が今の推定 + これ以下のとき [m]


@dataclass
class CorrectionRequest:
    """補正を試す依頼：(x, y, yaw) の ±xy_range・±yaw_range_deg（刻み yaw_step_deg）を探す."""

    t: float
    x: float              # 探索の中心（地図座標）
    y: float
    yaw: float
    xy_range: float
    yaw_range_deg: float
    yaw_step_deg: float
    yaw_known: bool       # 向きが GNSS・オドメトリから分かっているか（False は今の推定の向きを仮に使う）
    reason: str
    dist: float           # 依頼を出したときの mcl と RTK の距離 [m]
    h_acc: float


@dataclass
class CorrectionDecision:
    publish: bool
    x: float
    y: float
    yaw: float
    why: str


def wrap_angle(a: float) -> float:
    """角度を -pi..pi に収める."""
    return math.atan2(math.sin(a), math.cos(a))


def ll_to_enu(lat: float, lon: float, lat0: float, lon0: float) -> Tuple[float, float]:
    """緯度経度 [deg] を、原点 (lat0, lon0) のまわりの東・北 [m] にする（数 km 以内の近似）."""
    e = math.radians(lon - lon0) * math.cos(math.radians(lat0)) * EARTH_RADIUS_M
    n = math.radians(lat - lat0) * EARTH_RADIUS_M
    return e, n


def enu_to_map(e: float, n: float, g: Georef) -> Tuple[float, float]:
    """ENU のアンテナ位置を地図座標にする：R(theta)^T (E - t)."""
    c, s = math.cos(g.theta), math.sin(g.theta)
    de, dn = e - g.tx, n - g.ty
    return c * de + s * dn, -s * de + c * dn


def antenna_to_base(ax: float, ay: float, yaw: float, g: Georef) -> Tuple[float, float]:
    """地図座標のアンテナ位置から、base_link の位置を求める：p = a - R(yaw) lever."""
    c, s = math.cos(yaw), math.sin(yaw)
    return ax - (c * g.lever_x - s * g.lever_y), ay - (s * g.lever_x + c * g.lever_y)


def is_gnss_trusted(carr_soln: int, h_acc: float, p: GnssResetParams) -> bool:
    """RTK fixed で、hAcc が hacc_max 以下なら信じる（float は使わない）."""
    return carr_soln == CARR_SOLN_FIXED and h_acc <= p.hacc_max


def compose_odom_delta(pose: Tuple[float, float, float], odom_from: Tuple[float, float, float],
                       odom_to: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """地図での姿勢 pose（オドメトリ odom_from の時点）に、odom_from → odom_to の動きを足す."""
    dxo, dyo = odom_to[0] - odom_from[0], odom_to[1] - odom_from[1]
    c0, s0 = math.cos(odom_from[2]), math.sin(odom_from[2])
    lx, ly = c0 * dxo + s0 * dyo, -s0 * dxo + c0 * dyo        # odom_from から見た移動
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * lx - s * ly, pose[1] + s * lx + c * ly,
            wrap_angle(pose[2] + odom_to[2] - odom_from[2]))


def decide_correction(req: CorrectionRequest, refined: Optional[RefineResult],
                      current_cost: float, gnss_cost: Optional[float],
                      current_pose: Tuple[float, float, float],
                      p: GnssResetParams, rp: RefineParams) -> CorrectionDecision:
    """
    補正した姿勢を出すかどうか。今の推定より地図とよく重なり、十分に離れているときだけ出す.

    RTK から fallback_min_dist 以上離れている（見失っている）ときは、曖昧さの判定を lost_ambiguity_ratio まで緩める。
    それでも補正できなければ、向きが分かっていて、GNSS の姿勢が今の推定より悪くないときに GNSS の姿勢を出す。
    """
    lost = req.dist >= p.fallback_min_dist
    ratio_limit = p.lost_ambiguity_ratio if lost else rp.ambiguity_ratio
    if refined is not None and refined.is_ok(rp, ratio_limit):
        sep = math.hypot(refined.x - current_pose[0], refined.y - current_pose[1])
        dyaw = abs(math.degrees(wrap_angle(refined.yaw - current_pose[2])))
        if refined.cost > current_cost - p.improve_margin:
            return CorrectionDecision(False, refined.x, refined.y, refined.yaw, 'no_improvement')
        if sep < p.min_correction_xy and dyaw < p.min_correction_yaw_deg:
            return CorrectionDecision(False, refined.x, refined.y, refined.yaw, 'already_close')
        why = 'refined_lost' if lost and refined.is_ambiguous(rp) else 'refined'
        return CorrectionDecision(True, refined.x, refined.y, refined.yaw, why)
    if req.yaw_known and lost and gnss_cost is not None \
            and gnss_cost <= current_cost + p.fallback_cost_tol:
        return CorrectionDecision(True, req.x, req.y, req.yaw, 'fallback_gnss')
    why = 'refine_failed' if refined is None else (
        'ambiguous' if refined.is_ambiguous(rp, ratio_limit) else
        ('at_edge' if refined.at_edge else 'cost_high'))
    return CorrectionDecision(False, req.x, req.y, req.yaw, why)


@dataclass
class _Odom:
    t: float
    x: float
    y: float
    yaw: float
    v: float
    w: float


@dataclass
class _Mcl:
    t: float
    x: float
    y: float
    yaw: float


class GnssResetComponent:
    """オドメトリ・mcl・GNSS を順に受け取り、補正を試すときに CorrectionRequest を返す."""

    def __init__(self, georef: Georef, params: GnssResetParams) -> None:
        self.g = georef
        self.p = params
        self.odom: Optional[_Odom] = None
        self.mcl: Optional[_Mcl] = None
        self.div_start: Optional[float] = None
        self.next_try: float = -math.inf
        self.anchor: Optional[Tuple[float, float]] = None   # (mcl の向き, そのときのオドメトリの向き)
        self.hist: Deque[Tuple[float, float, float, float, float]] = deque()  # (t, gx, gy, ox, oy)
        self.track: Deque[Tuple[float, float, float, float]] = deque()  # (t, アンテナ x, y, オドメトリの向き)
        self.n_published = 0
        self.n_rejected = 0
        self.last_dist: Optional[float] = None
        self.last_trusted: float = -math.inf

    def update_odom(self, t: float, x: float, y: float, yaw: float, v: float, w: float) -> None:
        self.odom = _Odom(t, x, y, yaw, v, w)

    def update_mcl(self, t: float, x: float, y: float, yaw: float) -> None:
        self.mcl = _Mcl(t, x, y, yaw)

    def is_stopped(self) -> bool:
        o = self.odom
        return o is not None and abs(o.v) < self.p.stop_speed and \
            abs(o.w) < math.radians(self.p.stop_turn_rate_deg)

    def is_consistent(self, t: float) -> bool:
        """直近 consistency_sec の RTK とオドメトリの移動量が合っているか（誤った fix・跳びを除く）."""
        while self.hist and t - self.hist[0][0] > self.p.consistency_sec + 1e-9:
            self.hist.popleft()
        if not self.hist or t - self.hist[0][0] < 0.5 * self.p.consistency_sec:
            return False
        _, gx0, gy0, ox0, oy0 = self.hist[0]
        _, gx1, gy1, ox1, oy1 = self.hist[-1]
        dg = math.hypot(gx1 - gx0, gy1 - gy0)
        do = math.hypot(ox1 - ox0, oy1 - oy0)
        return abs(dg - do) <= self.p.consistency_tol

    def track_heading(self) -> Optional[float]:
        """RTK のアンテナ位置の動き（track_min_dist 以上、ほぼまっすぐ）から、今の車体の向きを出す."""
        o = self.odom
        if o is None or len(self.track) < 2:
            return None
        _, x1, y1, oy1 = self.track[-1]
        t1 = self.track[-1][0]
        for t0, x0, y0, oy0 in self.track:
            if t1 - t0 > self.p.track_window_sec:
                continue
            if math.hypot(x1 - x0, y1 - y0) < self.p.track_min_dist:
                return None   # これより新しい点はもっと近いので、見つからない
            if abs(wrap_angle(oy1 - oy0)) > math.radians(self.p.track_max_turn_deg):
                continue
            yaw = math.atan2(y1 - y0, x1 - x0)
            if o.v < 0.0:   # 後ろ向きに走っているとき、進行方向と車体の向きは逆
                yaw += math.pi
            return wrap_angle(yaw + wrap_angle(o.yaw - oy1))
        return None

    def choose_yaw(self) -> Tuple[Optional[float], str]:
        """
        補正に使う向きと決め方。手がかりが無く広く探すときは (None, 'search_wide')、.

        試さないときは (None, 理由)。
        """
        o = self.odom
        if o is None:
            return None, 'no_odom'
        if abs(o.v) >= self.p.min_speed:
            yaw = self.track_heading()
            if yaw is not None:
                return yaw, REASON_MOVING_TRACK
            return None, 'heading_unknown'
        if self.is_stopped():
            if self.anchor is not None:
                mcl_yaw0, odom_yaw0 = self.anchor
                return wrap_angle(mcl_yaw0 + wrap_angle(o.yaw - odom_yaw0)), REASON_STOPPED
            return None, REASON_SEARCH_WIDE
        return None, 'heading_unknown'

    def update_gnss(self, t: float, lat: float, lon: float, carr_soln: int,
                    h_acc: float) -> Optional[CorrectionRequest]:
        """GNSS を 1 つ受け取る。補正を試すときだけ CorrectionRequest を返す."""
        p = self.p
        if not is_gnss_trusted(carr_soln, h_acc, p):
            self.hist.clear()
            self.track.clear()
            self.last_dist = None
            return None
        if t - self.last_trusted > p.untrusted_gap_sec:
            self.div_start = None   # 長く途切れたら、離れた状態を数え直す
        self.last_trusted = t
        m, o = self.mcl, self.odom
        if m is None or o is None or t - m.t > p.mcl_timeout_sec or t - o.t > p.odom_timeout_sec:
            return None
        ax, ay = enu_to_map(*ll_to_enu(lat, lon, self.g.lat0, self.g.lon0), self.g)
        gx, gy = antenna_to_base(ax, ay, m.yaw, self.g)
        self.hist.append((t, gx, gy, o.x, o.y))
        self.track.append((t, ax, ay, o.yaw))
        while self.track and t - self.track[0][0] > p.track_window_sec:
            self.track.popleft()
        consistent = self.is_consistent(t)
        d = math.hypot(gx - m.x, gy - m.y)
        self.last_dist = d
        # 合っているとき、走っていれば向きを覚えておく（止まったあとの補正に使う）
        if d < p.agree_dist and abs(o.v) >= p.min_speed:
            self.anchor = (m.yaw, o.yaw)
        if d <= p.reset_dist:
            self.div_start = None
            return None
        if self.div_start is None:
            self.div_start = t
        hold = p.max_jump_hold_sec if d > p.max_jump else p.reset_hold_sec
        if t - self.div_start < hold or t < self.next_try or not consistent:
            return None
        yaw, reason = self.choose_yaw()
        if yaw is None and reason != REASON_SEARCH_WIDE:
            return None
        # 依頼を出したら、結果が返るまで（と見送り・補正のあと）は次を出さない
        self.next_try = math.inf
        if yaw is None:
            # 向きが分からないとアンテナ位置を補正できないので、アンテナ位置を中心に広く探す
            return CorrectionRequest(t, ax, ay, m.yaw, p.search_wide_xy, p.search_wide_yaw_deg,
                                     p.search_wide_step_yaw_deg, False, reason, d, h_acc)
        bx, by = antenna_to_base(ax, ay, yaw, self.g)
        return CorrectionRequest(t, bx, by, yaw, p.refine_xy, p.refine_yaw_deg,
                                 p.refine_step_yaw_deg, True, reason, d, h_acc)

    def cancel(self) -> None:
        """依頼を処理できなかった（地図・スキャンの準備前など）。次の GNSS ですぐ試し直す."""
        self.next_try = -math.inf

    def finish(self, t: float, published: bool) -> None:
        """依頼の結果を受け取る。出したら cooldown_sec、見送ったら retry_sec のあいだ次を試さない."""
        if published:
            self.n_published += 1
            self.next_try = t + self.p.cooldown_sec
            self.div_start = None
            self.hist.clear()
        else:
            self.n_rejected += 1
            self.next_try = t + self.p.retry_sec
