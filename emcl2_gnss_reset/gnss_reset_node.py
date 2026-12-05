#!/usr/bin/env python3
"""
GNSS リセットノード（ROS の入出力だけ）。判断は gnss_reset_component、補正は scan_match_component.

購読：/ublox_gps_node/navpvt、/mcl_pose、/odrive_odom、/scan、/map
出力：/initialpose（emcl2 を、補正した姿勢で置き直す）、gnss_reset/gnss_pose（RTK から出した位置、rviz 用）
"""
import csv
import ctypes
import math
import threading
from collections import deque
from typing import Deque, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from ublox_msgs.msg import NavPVT

from emcl2_gnss_reset.gnss_reset_component import (
    CorrectionRequest, Georef, GnssResetComponent, GnssResetParams, antenna_to_base,
    compose_odom_delta, decide_correction, enu_to_map, ll_to_enu)
from emcl2_gnss_reset.scan_match_component import (
    DistanceField, RefineParams, build_distance_field, refine_pose, scan_cost, scan_to_points)

CARRIER_SHIFT = 6
CARRIER_MASK = 3
MM_TO_M = 1e-3
LATLON_SCALE_DEG = 1e-7
ODOM_HISTORY_SEC = 10.0
QUEUE_DEPTH = 10
ODOM_QUEUE_DEPTH = 50
NOT_READY_LOG_SEC = 5.0


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def set_yaw(q, yaw: float) -> None:
    q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class GnssResetNode(Node):
    def __init__(self) -> None:
        super().__init__('gnss_reset')
        d = GnssResetParams()
        self.params = GnssResetParams(**{k: self.declare_parameter(k, getattr(d, k)).value
                                         for k in d.__dataclass_fields__})
        rd = RefineParams()
        self.rparams = RefineParams(**{
            k: self.declare_parameter(f'scan_match.{k}', getattr(rd, k)).value
            for k in rd.__dataclass_fields__})
        georef = Georef(**{k: float(self.declare_parameter(f'georef.{k}', 0.0).value)
                           for k in Georef.__dataclass_fields__})
        self.enabled = bool(self.declare_parameter('enable', True).value)
        self.frame_id = self.declare_parameter('global_frame_id', 'map').value
        self.base_frame = self.declare_parameter('base_frame_id', 'base_link').value
        self.occupied_thresh = int(self.declare_parameter('occupied_thresh', 65).value)
        self.initialpose_cov_xy = float(self.declare_parameter('initialpose_cov_xy', 0.25).value)
        self.initialpose_cov_yaw = float(
            self.declare_parameter('initialpose_cov_yaw', 0.0685).value)
        self.log_csv = self.declare_parameter('log_csv', '').value
        self.state_csv = self.declare_parameter('state_csv', '').value

        self.comp = GnssResetComponent(georef, self.params)
        self.lock = threading.Lock()
        self.field: Optional[DistanceField] = None
        self.scan: Optional[Tuple[float, LaserScan]] = None
        self.laser: Optional[Tuple[float, float, float]] = None
        self.odom_hist: Deque[Tuple[float, float, float, float]] = deque()
        self.mcl_hist: Deque[Tuple[float, float, float, float]] = deque()
        self.worker: Optional[threading.Thread] = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                              history=HistoryPolicy.KEEP_LAST, depth=QUEUE_DEPTH)
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', reliable)
        self.gnss_pose_pub = self.create_publisher(PoseStamped, 'gnss_reset/gnss_pose', reliable)
        odom_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                              history=HistoryPolicy.KEEP_LAST, depth=ODOM_QUEUE_DEPTH)
        self.create_subscription(Odometry, 'odrive_odom', self.on_odom, odom_qos)
        self.create_subscription(PoseWithCovarianceStamped, 'mcl_pose', self.on_mcl, reliable)
        self.create_subscription(NavPVT, 'ublox_gps_node/navpvt', self.on_navpvt, reliable)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.map_sub = self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        if self.state_csv:
            with open(self.state_csv, 'w', newline='') as f:
                csv.writer(f).writerow(['t', 'carr', 'h_acc', 'dist', 'hold', 'consistent',
                                        'yaw_reason', 'stopped', 'v', 'mcl_age', 'odom_age',
                                        'request'])
        if self.log_csv:
            with open(self.log_csv, 'w', newline='') as f:
                csv.writer(f).writerow(
                    ['t', 'reason', 'dist', 'h_acc', 'req_x', 'req_y', 'req_yaw', 'mcl_x', 'mcl_y',
                     'mcl_yaw', 'cur_cost', 'gnss_cost', 'ref_x', 'ref_y', 'ref_yaw', 'ref_cost',
                     'second_cost', 'at_edge', 'inlier', 'decision', 'published', 'pub_x', 'pub_y',
                     'pub_yaw', 'calc_sec'])
        self.get_logger().info(
            f'enable={self.enabled} reset_dist={self.params.reset_dist} '
            f'georef theta={georef.theta:.4f} t=({georef.tx:.2f},{georef.ty:.2f})')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- 入力 ----
    def on_map(self, m: OccupancyGrid) -> None:
        info = m.info
        if abs(yaw_of(info.origin.orientation)) > 1e-6:
            self.get_logger().error('map origin の回転には対応していません')
            return
        # コピーせずに読む（地図は 7700 万セルあるので、int16 に直すだけで 150 MB 使う）
        grid = np.frombuffer(m.data, dtype=np.int8).reshape(info.height, info.width)
        field = build_distance_field(grid, info.resolution, info.origin.position.x,
                                     info.origin.position.y, self.occupied_thresh,
                                     self.rparams.clip)
        with self.lock:
            self.field = field
        del grid
        # 地図は運用中に変わらないので、受け取ったら購読を外す。DDS の受信側が持つ地図のメッセージ
        # （77 MB）を手放し、OS に返す（地図を変えるときはノードを起動し直す）
        self.destroy_subscription(self.map_sub)
        self.map_sub = None
        try:
            ctypes.CDLL('libc.so.6').malloc_trim(0)
        except OSError:
            pass
        self.get_logger().info(f'map {info.width}x{info.height} res={info.resolution} を受け取りました')

    def on_scan(self, m: LaserScan) -> None:
        if self.laser is None:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, m.header.frame_id,
                                                     rclpy.time.Time())
                tr = tf.transform
                self.laser = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
                self.get_logger().info(f'laser 取付位置 {self.laser}')
            except TransformException:
                return
        with self.lock:
            self.scan = (self.now(), m)

    def on_odom(self, m: Odometry) -> None:
        t = self.now()
        p = m.pose.pose
        yaw = yaw_of(p.orientation)
        with self.lock:
            self.comp.update_odom(t, p.position.x, p.position.y, yaw,
                                  m.twist.twist.linear.x, m.twist.twist.angular.z)
            self.odom_hist.append((t, p.position.x, p.position.y, yaw))
            while self.odom_hist and t - self.odom_hist[0][0] > ODOM_HISTORY_SEC:
                self.odom_hist.popleft()

    def on_mcl(self, m: PoseWithCovarianceStamped) -> None:
        t = self.now()
        p = m.pose.pose
        with self.lock:
            self.comp.update_mcl(t, p.position.x, p.position.y, yaw_of(p.orientation))
            self.mcl_hist.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
            while self.mcl_hist and t - self.mcl_hist[0][0] > ODOM_HISTORY_SEC:
                self.mcl_hist.popleft()

    def on_navpvt(self, m: NavPVT) -> None:
        t = self.now()
        lat, lon = m.lat * LATLON_SCALE_DEG, m.lon * LATLON_SCALE_DEG
        carr = (m.flags >> CARRIER_SHIFT) & CARRIER_MASK
        with self.lock:
            req = self.comp.update_gnss(t, lat, lon, carr, m.h_acc * MM_TO_M)
            mcl = self.comp.mcl
            if self.state_csv:
                self.write_state(t, carr, m.h_acc * MM_TO_M, req is not None)
        self.publish_gnss_pose(lat, lon, mcl.yaw if mcl is not None else 0.0)
        if req is None:
            return
        if not self.enabled or self.field is None or self.scan is None or self.laser is None \
                or (self.worker is not None and self.worker.is_alive()):
            with self.lock:
                self.comp.cancel()
            self.get_logger().info(
                f'GNSS 補正の準備ができていません（enable={self.enabled} map={self.field is not None} '
                f'scan={self.scan is not None} laser={self.laser is not None}）',
                throttle_duration_sec=NOT_READY_LOG_SEC)
            return
        self.worker = threading.Thread(target=self.correct, args=(req,), daemon=True)
        self.worker.start()

    def write_state(self, t: float, carr: int, h_acc: float, requested: bool) -> None:
        c = self.comp
        o, m = c.odom, c.mcl
        with open(self.state_csv, 'a', newline='') as f:
            csv.writer(f).writerow([
                f'{t:.3f}', carr, f'{h_acc:.3f}',
                '' if c.last_dist is None else f'{c.last_dist:.2f}',
                '' if c.div_start is None else f'{t - c.div_start:.1f}',
                int(c.is_consistent(t)) if c.hist else '', c.choose_yaw()[1], int(c.is_stopped()),
                '' if o is None else f'{o.v:.3f}', '' if m is None else f'{t - m.t:.2f}',
                '' if o is None else f'{t - o.t:.2f}', int(requested)])

    # ---- 補正（別スレッド）----
    def _nearest(self, hist, t: float):
        best = None
        for row in hist:
            if best is None or abs(row[0] - t) < abs(best[0] - t):
                best = row
        return best

    def correct(self, req: CorrectionRequest) -> None:
        t_start = self.now()
        with self.lock:
            t_scan, scan = self.scan
            odom_at_scan = self._nearest(self.odom_hist, t_scan)
            mcl_at_scan = self._nearest(self.mcl_hist, t_scan)
            odom_at_req = self._nearest(self.odom_hist, req.t)
            field = self.field
        if odom_at_scan is None or mcl_at_scan is None or odom_at_req is None:
            with self.lock:
                self.comp.finish(self.now(), published=False)
            return
        lx, ly, lyaw = self.laser
        pts = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                             scan.range_max, lx, ly, lyaw, self.rparams.max_points)
        # GNSS の姿勢（req.t の時点）を、スキャンの時点に合わせる
        rx, ry, ryaw = compose_odom_delta((req.x, req.y, req.yaw), odom_at_req[1:],
                                          odom_at_scan[1:])
        refined = refine_pose(field, pts, rx, ry, ryaw, req.xy_range, req.yaw_range_deg,
                              req.yaw_step_deg, self.rparams)
        cur_pose = mcl_at_scan[1:]
        cur_cost = scan_cost(field, pts, *cur_pose)
        gnss_cost = scan_cost(field, pts, rx, ry, ryaw) if req.yaw_known else None
        dec = decide_correction(req, refined, cur_cost, gnss_cost, cur_pose, self.params,
                                self.rparams)
        pub_pose = None
        with self.lock:
            odom_now = self.odom_hist[-1] if self.odom_hist else odom_at_scan
        t_end = self.now()
        if dec.publish:
            pub_pose = compose_odom_delta((dec.x, dec.y, dec.yaw), odom_at_scan[1:], odom_now[1:])
            self.publish_initialpose(*pub_pose)
            ref_cost = refined.cost if refined else float('nan')
            self.get_logger().warn(
                f'GNSS 補正 #{self.comp.n_published + 1}: ({pub_pose[0]:.2f},{pub_pose[1]:.2f},'
                f'{math.degrees(pub_pose[2]):.1f}deg) {dec.why} reason={req.reason} '
                f'dist={req.dist:.2f} cost {cur_cost:.3f}->{ref_cost:.3f}')
        else:
            self.get_logger().info(
                f'GNSS 補正を見送り: {dec.why} reason={req.reason} dist={req.dist:.2f} '
                f'cur_cost={cur_cost:.3f}')
        with self.lock:
            self.comp.finish(t_end, published=dec.publish)
        if self.log_csv:
            r = refined
            with open(self.log_csv, 'a', newline='') as f:
                csv.writer(f).writerow([
                    f'{req.t:.3f}', req.reason, f'{req.dist:.3f}', f'{req.h_acc:.3f}', f'{rx:.3f}',
                    f'{ry:.3f}', f'{ryaw:.4f}', f'{cur_pose[0]:.3f}',
                    f'{cur_pose[1]:.3f}', f'{cur_pose[2]:.4f}', f'{cur_cost:.4f}',
                    '' if gnss_cost is None else f'{gnss_cost:.4f}',
                    *(['', '', '', '', '', '', ''] if r is None else
                      [f'{r.x:.3f}', f'{r.y:.3f}', f'{r.yaw:.4f}', f'{r.cost:.4f}',
                       f'{r.second_cost:.4f}', int(r.at_edge), f'{r.inlier_ratio:.3f}']),
                    dec.why, int(dec.publish),
                    *(['', '', ''] if pub_pose is None else [f'{v:.4f}' for v in pub_pose]),
                    f'{t_end - t_start:.2f}'])

    # ---- 出力 ----
    def publish_initialpose(self, x: float, y: float, yaw: float) -> None:
        out = PoseWithCovarianceStamped()
        out.header.frame_id = self.frame_id
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        set_yaw(out.pose.pose.orientation, yaw)
        out.pose.covariance[0] = out.pose.covariance[7] = self.initialpose_cov_xy
        out.pose.covariance[35] = self.initialpose_cov_yaw
        self.pub.publish(out)

    def publish_gnss_pose(self, lat: float, lon: float, yaw: float) -> None:
        g = self.comp.g
        ax, ay = enu_to_map(*ll_to_enu(lat, lon, g.lat0, g.lon0), g)
        bx, by = antenna_to_base(ax, ay, yaw, g)
        out = PoseStamped()
        out.header.frame_id = self.frame_id
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose.position.x, out.pose.position.y = bx, by
        set_yaw(out.pose.orientation, yaw)
        self.gnss_pose_pub.publish(out)


def main() -> None:
    rclpy.init()
    node = GnssResetNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
