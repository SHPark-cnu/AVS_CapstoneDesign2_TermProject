#!/usr/bin/env bash
# run_all.sh — 텀프로젝트 한 번에 띄우기 : 가제보(해양누리 월드) + 배 풀기 + 인지 노드 둘
#
#   bash run_all.sh                         # 창을 띄운다 (gui)
#   MODE=shot bash run_all.sh               # 녹화용 창 크기 (1760 x 980)
#   DOCK_TARGET="빨강 삼각형" bash run_all.sh  # 지정 표식 (기본 "초록 원형")
#
#   그 다음 MATLAB 에서  setup  →  TP_auto_vrx 모델의 Run.   끝낼 때는 이 터미널에서 Ctrl+C (또는 bash stop.sh)
#
#   이 스크립트가 띄우는 것
#     1) 가제보        강의자료의 TP_haeyang/run_haeyang.sh lite <MODE>   (월드·배는 강의 제공물 그대로)
#     2) 배 풀기       gz topic -t /vrx/release
#     3) 인지 노드 둘  ros/tp_perception_node.py (카메라) · ros/tp_obstacle_node.py (라이다)
#   **제어 노드는 없다** — 제어명령은 Simulink 가 낸다 (규정 4.2(12), 요구조건 4-C2)
#
#   강의자료 위치가 다르면 :  COURSE_DIR=<60-텀프로젝트 폴더> bash run_all.sh

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COURSE="${COURSE_DIR:-$HOME/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트}"
MODE="${MODE:-gui}"
DOCK_TARGET="${DOCK_TARGET:-초록 원형}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
LOG="$HOME/tp_logs"
mkdir -p "$LOG"

[ -f "$COURSE/TP_haeyang/run_haeyang.sh" ] || {
  echo "강의자료를 못 찾음: $COURSE/TP_haeyang/run_haeyang.sh"
  echo "  COURSE_DIR=<60-텀프로젝트 폴더의 경로> bash run_all.sh  로 알려 줄 것 (cd ~/Capstone-Design && git pull 먼저)"
  exit 1; }

source /opt/ros/humble/setup.bash
source ~/vrx_ws/install/setup.bash

echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID   GZ_PARTITION=$GZ_PARTITION   지정 표식 : $DOCK_TARGET"
echo "로그 : $LOG"

#  0) 앞서 띄운 것이 남아 있으면 끈다 — 남은 gz sim 은 메모리를 수십 GB 까지 먹는다
echo "[0/3] 남은 가제보 정리 (stop.sh)"
bash "$HERE/stop.sh" || exit 1

PIDS=()
cleanup() {
  trap - EXIT INT TERM
  echo; echo "끄는 중 — 남은 gz sim 까지 정리한다 (stop.sh) ..."
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
  sleep 1
  bash "$HERE/stop.sh"
}
trap cleanup EXIT INT TERM

#  1) 가제보
echo "[1/3] 가제보 (해양누리 · lite · $MODE) — 처음 한 번은 배를 만드느라 1 분쯤 더 걸린다"
bash "$COURSE/TP_haeyang/run_haeyang.sh" lite "$MODE" > "$LOG/gazebo.log" 2>&1 &
PIDS+=($!)
for i in $(seq 1 180); do
  if ros2 topic list 2>/dev/null | grep -q '/wamv/sensors/gps/gps/fix'; then break; fi
  if ! kill -0 "${PIDS[0]}" 2>/dev/null; then echo "가제보가 멈췄다 — $LOG/gazebo.log 를 볼 것"; tail -20 "$LOG/gazebo.log"; exit 1; fi
  sleep 1
done
ros2 topic list 2>/dev/null | grep -q '/wamv/sensors/gps/gps/fix' || { echo "3 분 안에 GPS 토픽이 안 떴다 — $LOG/gazebo.log"; exit 1; }
echo "     토픽이 떴다"
sleep 5

#  2) 배 풀기 — Simulink 가 Run 해서 /tp/mode 를 처음 낼 때 푼다.
#     미리 풀면 MATLAB 을 기다리는 동안 배가 파도에 밀려 출발선에서 몇 m 떠내려간다 (2026-12-05 실측 : 동쪽 4.5 m)
echo "[2/3] 배 풀기 — MATLAB 에서 Run 을 누르면 그때 푼다"
( timeout 3600 ros2 topic echo --once /tp/mode std_msgs/msg/Float64 > /dev/null 2>&1 \
  && gz topic -t /vrx/release -m gz.msgs.Empty -p "" && sleep 1 && gz topic -t /vrx/release -m gz.msgs.Empty -p "" \
  && echo "     배를 풀었다 (Simulink 가 시작했다)" ) &
PIDS+=($!)

#  3) 인지 노드 — ~/.local 의 NumPy 2 를 피한다 (요구조건 9 장 : cv_bridge 는 NumPy 1 용)
echo "[3/3] 인지 노드 둘"
PYTHONNOUSERSITE=1 python3 "$HERE/ros/tp_perception_node.py" --target "$DOCK_TARGET" > "$LOG/perception.log" 2>&1 &
PIDS+=($!)
PYTHONNOUSERSITE=1 python3 "$HERE/ros/tp_obstacle_node.py" > "$LOG/obstacle.log" 2>&1 &
PIDS+=($!)
sleep 3
for t in /tp/dock_bay /tp/search_dir /tp/obs_min; do
  ros2 topic list 2>/dev/null | grep -q "^$t\$" && echo "     $t  OK" || echo "     $t  아직 안 보임 — $LOG/perception.log · obstacle.log"
done

cat <<MSG

준비 끝.  이제 MATLAB 에서
    cd <이 저장소 폴더>      (예: cd('\\\\wsl.localhost\\Ubuntu-22.04\\home\\<사용자>\\<저장소 폴더>'))
    setup
    →  TP_auto_vrx 모델 창에서 Run

끝낼 때는 이 터미널에서 Ctrl+C   (가제보·인지 노드를 함께 끈다)
MSG
wait "${PIDS[0]}"
