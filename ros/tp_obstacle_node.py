#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tp_obstacle_node.py — 라이다 인지 노드 (장애물 앞쪽 최근접 거리)

    ROS 2 쪽은 **인지만** 한다 — 이 노드는 거리 두 개를 잴 뿐 명령을 내지 않는다.
    Simulink 의 PathLOS 가 이 거리로 장애물 구간의 속도를 줄인다 (회피 길은 Simulink 의 6 번 경로).

    받는 것   /wamv/sensors/lidars/lidar_wamv_sensor/points   (PointCloud2, Best Effort, 약 10 Hz)
    내는 것   /tp/obs_min   std_msgs/Float64   앞쪽 ±fov 안에서 라이다로부터 가장 가까운 점까지 [m]. 없으면 99
              /tp/obs_brg   std_msgs/Float64   그 점의 방위 [deg] (선수 기준, 우현 +)            — 기록용

    거르는 것 (see_obstacle_cloud.py 와 같은 생각, 요구조건 7-7 절의 실측)
      수면 반사   라이다는 수면 위 약 1.8 m 에 있다 → 라이다 좌표 z 가 -1.8 + 0.25 보다 낮은 점은 버린다
      자기 배     선수 끝이 라이다 앞 1.75 m, 반폭 1.23 m → 그 안쪽 점은 버린다
      하늘        z 가 3 m 넘는 점은 버린다
    알아 둘 것 — 라이다 2 m 안쪽은 사각이다 (요구조건 7-7). 그래서 회피 길은 지도로 미리 정하고,
                 라이다는 "가까워지면 천천히" 에만 쓴다.

    python3 tp_obstacle_node.py --fov 40
"""
import argparse
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Float64
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

LIDAR_POINTS = '/wamv/sensors/lidars/lidar_wamv_sensor/points'
SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)


class Obstacle(Node):
    def __init__(self, a):
        super().__init__('tp_obstacle')
        self.a = a
        self.create_subscription(PointCloud2, LIDAR_POINTS, self.on_pc, SENSOR_QOS)
        self.p_min = self.create_publisher(Float64, '/tp/obs_min', 10)
        self.p_brg = self.create_publisher(Float64, '/tp/obs_brg', 10)
        os.makedirs(a.logdir, exist_ok=True)
        self.logf = open(os.path.join(a.logdir, 'obstacle_%s.csv' % time.strftime('%Y%m%d_%H%M%S')), 'w')
        self.logf.write('wall,n_pts,obs_min,obs_brg\n')
        self.n = 0
        self.get_logger().info('라이다 노드 시작 — 앞쪽 ±%.0f°, 수면 위 %.2f m 위만' % (a.fov, a.z_water_cut))

    def on_pc(self, msg):
        rec = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        try:
            xyz = np.stack([rec['x'], rec['y'], rec['z']], axis=-1).astype(np.float64)
        except (TypeError, IndexError, ValueError):
            xyz = np.array([[p[0], p[1], p[2]] for p in rec], dtype=np.float64).reshape(-1, 3)
        d, b, n = float('inf'), 0.0, 0
        if len(xyz):
            x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
            ang = np.degrees(np.arctan2(y, x))
            keep = (x > 0.3) & (np.abs(ang) < self.a.fov) & \
                   (z > self.a.z_lidar + self.a.z_water_cut) & (z < 3.0) & \
                   ~((x < self.a.self_x) & (np.abs(y) < self.a.self_y))
            n = int(keep.sum())
            if n:
                r = np.hypot(x[keep], y[keep])
                i = int(np.argmin(r))
                d = float(r[i])
                b = float(-ang[keep][i])            # 라이다 y 는 좌현 + → 우현 + 로 뒤집는다
        out = Float64()
        out.data = d if math.isfinite(d) else 99.0
        self.p_min.publish(out)
        ob = Float64()
        ob.data = b
        self.p_brg.publish(ob)
        self.n += 1
        if self.n % 5 == 0:
            self.logf.write('%.3f,%d,%.2f,%.1f\n' % (time.time(), n, out.data, b))

    def destroy_node(self):
        try:
            self.logf.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fov', type=float, default=40.0, help='앞쪽 반각 [deg] — TP_auto_setup 의 obs_fov 와 같게')
    ap.add_argument('--z-lidar', dest='z_lidar', type=float, default=-1.8, help='라이다 좌표에서 수면의 z [m]')
    ap.add_argument('--z-water-cut', dest='z_water_cut', type=float, default=0.25, help='수면 위 이 높이 아래는 버린다')
    ap.add_argument('--self-x', dest='self_x', type=float, default=2.0, help='라이다 앞 이 거리 안쪽의 자기 배를 버린다')
    ap.add_argument('--self-y', dest='self_y', type=float, default=1.5)
    ap.add_argument('--logdir', default=os.path.expanduser('~/tp_logs'))
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = Obstacle(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
