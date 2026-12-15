#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tp_perception_node.py — 카메라 인지 노드 (게이트 · 도킹 표식 · 탐색 부표)

    ROS 2 쪽은 **인지만** 한다 (요구조건 3-6 절 · 4-C2).
    이 노드는 제어명령을 만들지 않는다 — 추력 · 속도 · 선수각 명령은 하나도 내지 않는다.
    Simulink 가 /tp/mode 로 지금 무슨 구간인지 알려 주면, 그 구간에 맞는 것만 본다.

    받는 것
      /wamv/sensors/cameras/front_camera_sensor/image_raw · camera_info   (Best Effort)
      /wamv/sensors/position/ground_truth_odometry    배의 자리 — 표식이 어느 베이인지 세계 좌표로 옮길 때만
      /tp/mode   std_msgs/Float64    Simulink Stateflow 의 모드 번호

    내는 것 (std_msgs/Float64, 5 Hz)
      /tp/gate_brg     모드 1  게이트 통과 방위 [deg] (선수 기준, 우현 +).  한 쌍이 아니면 NaN   — 기록용
      /tp/dock_bay     모드 3~7 지정 표식이 있는 베이의 동 [m] (-8.6 · 0 · 8.6).  아직 못 고르면 NaN
      /tp/search_dir   모드 8  앞에 보이는 탐색 부표의 선회 방향 (+1 우현 · -1 좌현).  모르면 0
      /tp/search_color 모드 8  1 빨강 · 2 초록 · 3 노랑 · 0 모름                          — 기록용

    남기는 것 — 인지가 "색을 맞게 읽었다" 는 증거 (요구조건 3 장, 계획서 7-2 기본 단)
      ~/tp_logs/percep_<시각>.csv     프레임마다 무엇을 보았는가
      ~/tp_logs/img_<시각>/*.png      구간마다 처음 잡은 장면에 네모를 얹은 그림

    지정 표식 — 경기 전에 주어진다.  DOCK_TARGET="초록 원형"  (또는 "green circle")
      표식은 색 5 × 모양 3 의 임의 조합이므로 **색과 모양을 둘 다** 본다 (요구조건 2 장 경고).
      모양 판정은 17 m 에서 흔들리므로(요구조건 7-2) 색이 맞고 모양이 '모름' 이면 반 표만 준다.

    python3 tp_perception_node.py --target "초록 원형"
"""
import argparse
import csv
import math
import os
import sys
import time
from collections import deque, Counter

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Float64
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tp_percep as tp                                         # noqa: E402  (강의 제공 공용부)

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)

#  코스 (NED: 북 x, 동 y) — matlab/TP_course.m 과 같은 값
BAY_E = [-8.6, 0.0, 8.6]
PLACARD_N = 29.38
SEARCH_NE = [(28.0, -31.0), (23.0, -57.0), (7.0, -42.0)]      # 탐색 부표 자리 (TP_course.m C.search) — 색은 모른다
TURN = {'빨강': +1, '초록': +1, '노랑': -1}                    # 규정 5.2(6)
COLOR_CODE = {'빨강': 1, '초록': 2, '노랑': 3}
EN2KO = {'red': '빨강', 'green': '초록', 'blue': '파랑', 'orange': '주황', 'yellow': '노랑',
         'triangle': '삼각형', 'circle': '원형', 'square': '네모'}
PLACARD_COLORS = ['빨강', '초록', '파랑', '노랑', '주황']


def parse_target(s):
    w = [EN2KO.get(t.lower(), t) for t in s.replace(',', ' ').split()]
    col = next((t for t in w if t in PLACARD_COLORS), '초록')
    shp = next((t for t in w if t in ('삼각형', '원형', '네모')), '원형')
    return col, shp


class Perception(Node):
    def __init__(self, a):
        super().__init__('tp_perception')
        self.a = a
        self.tcol, self.tshp = parse_target(a.target)
        self.bridge = CvBridge()
        self.img = None
        self.K = None
        self.pose = None            # (북, 동, psi)
        self.mode = -1
        self.create_subscription(Image, tp.CAM_IMAGE, self.on_img, SENSOR_QOS)
        self.create_subscription(CameraInfo, tp.CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.on_odom, SENSOR_QOS)
        self.create_subscription(Float64, '/tp/mode', self.on_mode, 10)
        self.p_gate = self.create_publisher(Float64, '/tp/gate_brg', 10)
        self.p_bay = self.create_publisher(Float64, '/tp/dock_bay', 10)
        self.p_sdir = self.create_publisher(Float64, '/tp/search_dir', 10)
        self.p_scol = self.create_publisher(Float64, '/tp/search_color', 10)

        self.votes = Counter()      # 도킹 — 베이 번호마다 표
        self.bay = float('nan')
        self.srec = deque(maxlen=5)  # 탐색 — 최근 다섯 장의 색
        self.sdec = None            # 탐색 — 이 부표의 색으로 정한 것 (다섯 장 중 셋 이상)
        self.sidx = 0               # 탐색 — 지금 향하는 부표 (0, 1, 2) : SearchGo 에 들어온 횟수로 센다
        self.saved = set()
        self.t_gate_img = 0.0
        self.n_gate_img = 0
        stamp = time.strftime('%Y%m%d_%H%M%S')
        os.makedirs(a.logdir, exist_ok=True)
        self.imgdir = os.path.join(a.logdir, 'img_' + stamp)
        os.makedirs(self.imgdir, exist_ok=True)
        self.logf = open(os.path.join(a.logdir, 'percep_%s.csv' % stamp), 'w', newline='')
        self.log = csv.writer(self.logf)
        self.log.writerow(['wall', 'mode', 'kind', 'value', 'detail'])
        self.create_timer(1.0 / a.rate, self.tick)
        self.get_logger().info('인지 노드 시작 — 지정 표식 : %s %s,  로그 %s' % (self.tcol, self.tshp, a.logdir))

    # ── 받기 ──────────────────────────────────────────────────────────────
    def on_img(self, m):
        self.img = m

    def on_info(self, m):
        self.K = (float(m.k[0]), float(m.k[2]))

    def on_mode(self, m):
        new = int(round(m.data))
        if new != self.mode:
            self.get_logger().info('모드 %d → %d' % (self.mode, new))
            if new == 3:
                self.votes.clear()
            if new == 8:
                self.srec.clear()
                self.sdec = None
                self.sidx = min(self.sidx + 1, 2) if self.mode == 9 else 0
        self.mode = new

    def on_odom(self, m):
        p = m.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        psi = math.atan2(math.sin(math.pi / 2 - yaw), math.cos(math.pi / 2 - yaw))
        self.pose = (p.position.y, p.position.x, psi)     # ENU → NED

    # ── 한 번 보기 ────────────────────────────────────────────────────────
    def tick(self):
        if self.img is None or self.K is None:
            return
        m = self.mode
        if m == 1:
            self.do_gate()
        elif m == 3:
            self.do_dock()
        elif m == 8:
            self.do_search()
        else:
            self.pub(self.p_sdir, 0.0)
        #  도킹 결과는 도킹이 끝날 때까지 계속 낸다 (Simulink 는 1 초 넘게 오래된 값을 버린다)
        if 3 <= m <= 7:
            self.pub(self.p_bay, self.bay)

    def frame(self):
        return self.bridge.imgmsg_to_cv2(self.img, desired_encoding='bgr8')

    def pub(self, p, v):
        msg = Float64()
        msg.data = float(v)
        p.publish(msg)

    def snap(self, key, img):
        if key in self.saved:
            return
        self.saved.add(key)
        tp.save_png(img, os.path.join(self.imgdir, '%s.png' % key))

    # ── 게이트 (기록용) ──────────────────────────────────────────────────
    def do_gate(self):
        bgr = self.frame()
        fx, cx = self.K
        red = tp.find_blobs(bgr, '빨강', 80, top=1)
        grn = tp.find_blobs(bgr, '초록', 80, top=1)
        if red and grn:
            br = tp.bearing_deg(red[0]['u'], fx, cx)
            bg = tp.bearing_deg(grn[0]['u'], fx, cx)
            mid = (br + bg) / 2.0
            ok = br > bg                 # 빨강이 우현이어야 규정대로 들어가는 자세
            self.pub(self.p_gate, mid)
            self.log.writerow([time.time(), 1, 'gate', '%.1f' % mid,
                               'red %+.1f green %+.1f %s' % (br, bg, 'RED-STBD' if ok else 'RED-PORT?')])
            if time.time() - self.t_gate_img > 4.0 and self.n_gate_img < 6:
                self.t_gate_img = time.time()
                self.n_gate_img += 1
                self.snap('gate_%02d' % self.n_gate_img,
                          tp.draw_blobs(bgr, red + grn, 'gate pass %+.1f deg' % mid, fx, cx))
        else:
            self.pub(self.p_gate, float('nan'))

    # ── 도킹 표식 ────────────────────────────────────────────────────────
    def do_dock(self):
        if self.pose is None:
            return
        bgr = self.frame()
        fx, cx = self.K
        h, w = bgr.shape[:2]
        v0, v1 = int(h * self.a.sky_cut), int(h * self.a.water_cut)
        band = bgr[v0:v1, :].copy()
        area = float(band.shape[0] * band.shape[1])
        n0, e0, psi = self.pose
        found = []
        for col in PLACARD_COLORS:
            for b in tp.find_blobs(band, col, self.a.min_area, top=6):
                if b['면적'] > area * 0.04 or b['w'] > w * 0.25:
                    continue                         # 바다 · 하늘 · 수평선
                b['v'] += v0
                b['y'] += v0
                b['모양'] = tp.shape_of(b)
                brg = tp.bearing_deg(b['u'], fx, cx)
                beta = psi + math.radians(brg)
                if math.cos(beta) < 0.3:
                    continue
                e = e0 + (PLACARD_N - n0) * math.tan(beta)          # 표지판 줄(북 29.38)에서의 동
                k = int(np.argmin([abs(e - be) for be in BAY_E]))
                if abs(e - BAY_E[k]) > 3.0:
                    continue
                b['bay'] = k
                b['e'] = e
                b['brg'] = brg
                found.append(b)
        for b in found:
            if b['색'] != self.tcol:
                continue
            if b['모양'] == self.tshp:
                self.votes[b['bay']] += 2
            elif b['모양'] == '모름':
                self.votes[b['bay']] += 1            # 색만 맞음 — 반 표
        desc = ' | '.join('%s %s bay%d e%+.1f' % (b['색'], b['모양'], b['bay'], b['e']) for b in found)
        if self.votes:
            (kb, vb), = self.votes.most_common(1)
            others = sum(v for k, v in self.votes.items() if k != kb)
            if vb >= self.a.votes and vb >= 2 * others:
                if math.isnan(self.bay) or self.bay != BAY_E[kb]:
                    self.get_logger().info('지정 표식 %s %s → 베이 동 %+.1f (표 %s)'
                                           % (self.tcol, self.tshp, BAY_E[kb], dict(self.votes)))
                self.bay = BAY_E[kb]
        self.log.writerow([time.time(), 3, 'placard', '%.1f' % self.bay, desc + '  votes ' + str(dict(self.votes))])
        if found:
            img = tp.draw_blobs(bgr, found, 'target %s/%s -> bay e %.1f' % (
                {'빨강': 'RED', '초록': 'GREEN', '파랑': 'BLUE', '노랑': 'YELLOW', '주황': 'ORANGE'}[self.tcol],
                {'삼각형': 'TRI', '원형': 'CIR', '네모': 'SQR'}[self.tshp], self.bay), fx, cx)
            self.snap('dock', img)

    # ── 탐색 부표 ────────────────────────────────────────────────────────
    def do_search(self):
        bgr = self.frame()
        fx, cx = self.K
        #  지금 향하는 부표가 화면 어디쯤 있어야 하는가 — 배 자리(odom)와 부표 자리로 셈한다.
        #  그 방위 ± search_gate 안의 덩어리만 그 부표로 본다.  화면 가장자리에 걸린
        #  장애물 구역의 빨강 · 초록 물체를 부표로 읽던 것을 막는다
        #  (2026-12-15 가제보 : 노랑 부표로 가는 길에 다른 물체를 읽어 시계로 돎)
        #  크기 조건 — 부표까지 거리 dist 에서 부표가 차지할 넓이는 대략 search_k / dist² [px].
        #  그 1/4 보다 작은 덩어리는 더 멀리 있는 다른 물체로 본다
        #  (2026-12-15 가제보 로그 : 노랑 9~14 m 에서 3000~6000 px 인데, 같은 방위의 빨강 · 초록 336 · 246 px 를
        #   잡아 방향이 뒤집혔다.  빨강 부표는 33 m 에서도 345 px 라 이 조건에 걸리지 않는다)
        pred = None
        amin = self.a.search_area
        if self.pose is not None:
            n0, e0, psi = self.pose
            bn, be = SEARCH_NE[self.sidx]
            d = math.degrees(math.atan2(be - e0, bn - n0) - psi)
            pred = (d + 180.0) % 360.0 - 180.0
            dist = max(math.hypot(bn - n0, be - e0), 1.0)
            amin = max(amin, 0.25*self.a.search_k/(dist*dist))
        best = None
        for col in TURN:
            for b in tp.find_blobs(bgr, col, amin, top=2):
                brg = tp.bearing_deg(b['u'], fx, cx)
                if abs(brg) > self.a.search_fov:
                    continue
                if pred is not None and abs(brg - pred) > self.a.search_gate:
                    continue
                if best is None or b['면적'] > best['면적']:
                    best = b
                    best['brg'] = brg
        if best is None:
            #  가까이 가면 부표가 화면 밖으로 나간다 — 이미 읽은 색은 이 부표에 닿을 때까지 계속 낸다
            self.pub(self.p_sdir, TURN[self.sdec] if self.sdec else 0.0)
            self.pub(self.p_scol, COLOR_CODE[self.sdec] if self.sdec else 0.0)
            return
        self.srec.append(best['색'])
        col, n = Counter(self.srec).most_common(1)[0]
        if n >= 3 and self.sdec is None:
            self.sdec = col          # 한 번 정하면 이 부표에 닿을 때까지 바꾸지 않는다
        if self.sdec:
            self.pub(self.p_sdir, TURN[self.sdec])
            self.pub(self.p_scol, COLOR_CODE[self.sdec])
        else:
            self.pub(self.p_sdir, 0.0)
        self.log.writerow([time.time(), 8, 'search', col,
                           'buoy %d  largest %s %.0f px %+.1f deg (expected %+.1f)  -> %s' % (
                               self.sidx + 1, best['색'], best['면적'], best['brg'],
                               pred if pred is not None else float('nan'),
                               '우현선회' if TURN[col] > 0 else '좌현선회')])
        key = 'search_%s' % {'빨강': 'red', '초록': 'green', '노랑': 'yellow'}[best['색']]
        self.snap(key, tp.draw_blobs(bgr, [best], 'search %s -> %s' % (
            key[7:].upper(), 'STARBOARD' if TURN[best['색']] > 0 else 'PORT'), fx, cx))

    def destroy_node(self):
        try:
            self.logf.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', default=os.environ.get('DOCK_TARGET', '초록 원형'),
                    help='지정 표식 "색 모양" (예: "초록 원형", "red triangle")')
    ap.add_argument('--rate', type=float, default=5.0, help='처리 주기 [Hz]')
    ap.add_argument('--logdir', default=os.path.expanduser('~/tp_logs'))
    ap.add_argument('--sky-cut', type=float, default=0.30)
    ap.add_argument('--water-cut', type=float, default=0.75)
    ap.add_argument('--min-area', type=int, default=100)
    ap.add_argument('--votes', type=int, default=6, help='이만큼 표가 모이면 베이를 고른다')
    ap.add_argument('--search-area', type=int, default=200)
    ap.add_argument('--search-fov', type=float, default=40.0,
                    help='탐색 부표를 볼 앞쪽 반각 [deg] — 카메라 화각 끝까지. 다른 물체는 search-gate 로 거른다'
                         ' (2026-12-15 : 20° 로는 접선으로 다가가는 노랑 부표가 화면 가장자리(32~40°)에만 있어 한 번도 못 읽고'
                         ' 규정표 값으로 돌았다)')
    ap.add_argument('--search-k', type=float, default=400000.0,
                    help='부표 넓이 ≈ search_k / 거리² [px] (640 x 360 화면, 가제보 로그로 맞춤)')
    ap.add_argument('--search-gate', type=float, default=10.0,
                    help='향하는 부표의 예상 방위에서 이만큼 [deg] 안의 덩어리만 그 부표로 본다')
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = Perception(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
