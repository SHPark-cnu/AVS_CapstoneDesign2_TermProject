#!/usr/bin/env bash
# stop.sh — 인지 노드 · 가제보 · 브리지를 확실히 끈다 (강의자료 W03_vrx_lite/stop_vrx.sh 와 같은 방식)
#
#   bash stop.sh          # 끄고, 남은 것이 없는지 확인
#   bash stop.sh check    # 끄지 않고 떠 있는 것만 보여 줌
#
#   언제 쓰는가 — run_all.sh 가 시작할 때와 Ctrl+C 로 끝날 때 **스스로 부른다**.
#   손으로 부를 때는 터미널을 Ctrl+C 없이 닫았거나, 배가 두 척 보이거나, RTF 가 갑자기 떨어질 때.
#   남은 gz sim server 는 메모리를 수십 GB 까지 먹는다.
#
#   두 번 끄는 까닭 (stop_vrx.sh 머리말, 2026-10-16 실측)
#     고아가 된 gz sim server 와 parameter_bridge 는 보통의 종료 신호(TERM)를 무시하고 남는다.
#     TERM 으로 3 초 기다린 뒤 남은 것을 KILL 로 끈다.
#   패턴의 첫 글자를 [ ] 로 감싼 까닭 — pkill 이 자기 명령줄을 잡아 이 셸이 먼저 죽지 않게
#   **주의** 프로세스 이름으로 끄므로 같은 PC 의 다른 가제보까지 끈다 (stop_vrx.sh 와 같다)

PAT='[g]z sim|[v]rx_gz|[v]rx_ros|[r]os_gz_bridge|[p]arameter_bridge|[r]uby .*gz|[m]onitor_sim|[r]os2 launch vrx_gz|[h]aeyang.launch.py|[t]p_perception_node.py|[t]p_obstacle_node.py|[r]os2 topic echo --once /tp/mode'
Q="$1"
say() { [ "$Q" = quiet ] || echo "$@"; }
show() { pgrep -af "$PAT" | cut -c1-110; }

if [ "$Q" = "check" ]; then
  echo "떠 있는 가제보 · 인지 노드 관련 프로세스: $(pgrep -f "$PAT" | wc -l) 개"
  show
  exit 0
fi

n0=$(pgrep -f "$PAT" | wc -l)
say "끄기 전: $n0 개"
[ "$n0" -eq 0 ] && { say "떠 있는 것이 없음 — 바로 띄우면 됨"; exit 0; }

pkill -TERM -f "$PAT"; sleep 3
n1=$(pgrep -f "$PAT" | wc -l)
if [ "$n1" -gt 0 ]; then
  say "TERM 뒤 남은 것: $n1 개 → KILL"
  pkill -KILL -f "$PAT"; sleep 1
fi
n2=$(pgrep -f "$PAT" | wc -l)
if [ "$n2" -eq 0 ]; then
  say "끈 뒤: 0 개 — 정리 완료"
else
  echo "끈 뒤에도 $n2 개 남음:"; show
  echo "WSL 을 통째로 다시 시작: Windows PowerShell 에서  wsl --shutdown"
  exit 1
fi
