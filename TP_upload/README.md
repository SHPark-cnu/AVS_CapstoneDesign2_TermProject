# 텀프로젝트 — KABOAT 종합임무 자율 주행 (해양누리 월드)

캡스톤디자인 2026-2 · 자율운항시스템공학과

출발선에서 종료 게이트까지 **한 번에** 7 구간을 돈다.
항로추종(게이트 6) → WP1 위치유지 → 도킹(지정 표식 베이, 순수 옆걸음) → 탐색(빨강·초록·노랑 3 색 선회) → WP2 위치유지 → 장애물회피 → 종료 게이트

- **판단** : Stateflow 차트 하나 (`Mission/MissionFSM`, 상태 14 개)
- **유도·제어·추력배분** : 전부 Simulink (`Guidance` → `Control` → `Allocation`)
- **인지** : ROS 2 파이썬 노드 둘 (카메라 · 라이다). 인지 값만 토픽으로 낸다. 제어 루프 없음
- **GCS** : MATLAB 위성지도 GCS. 모니터링만 하고 입력은 받지 않는다 (규정 4.2(12))

## 제출물 한눈에

| 무엇 | 어디 |
|---|---|
| 발표 PPT | `docs/` |
| 연속 완주 녹화 영상 | `videos/` |
| 소스코드 원본 | `matlab/` (Simulink · Stateflow) · `ros/` (ROS 2 인지) · `run_all.sh` · `stop.sh` · `setup.m` |
| 채점표 (스스로 평가한 점수) | PPT 마지막 장 · `runs/` 의 사전 점검 결과 |

---

## 1. ROS 2 실행 방법 (WSL 터미널)

### 처음 한 번

- 강의자료를 최신으로 받는다: `cd ~/Capstone-Design && git pull`
- 이 저장소를 받는다: `cd ~ && git clone <이 저장소 주소>` (아래 `<저장소 폴더>` 는 clone 으로 생긴 폴더 이름)
- 필요한 것: ROS 2 Humble, `~/vrx_ws` (VRX), 강의자료 저장소 `~/Capstone-Design`

### 매번

```bash
cd ~/<저장소 폴더> && bash run_all.sh
```

`run_all.sh` 가 차례로 하는 일

| 단계 | 하는 일 |
|---|---|
| 0 | 남은 가제보 정리 (`stop.sh`) |
| 1 | 가제보 — 강의자료의 `TP_haeyang/run_haeyang.sh lite gui` (해양누리 월드, 배는 출발선) |
| 2 | 배 풀기 — MATLAB 에서 Run 을 눌러 Simulink 가 `/tp/mode` 를 처음 낼 때 `/vrx/release` |
| 3 | 인지 노드 둘 — `ros/tp_perception_node.py` (카메라) · `ros/tp_obstacle_node.py` (라이다) |

- 환경변수 `ROS_DOMAIN_ID=7` · `GZ_PARTITION=hy1` 은 스크립트가 직접 넣는다. `.bashrc` 에 기대지 않는다.
- `준비 끝.` 이 뜨면 MATLAB 으로 넘어간다. 이 터미널은 닫지 않는다.
- 끝낼 때 : 이 터미널에서 Ctrl+C — 가제보 · 인지 노드 · 남은 `gz sim` 까지 정리한다. 터미널을 그냥 닫았으면 `bash stop.sh`.
- 지정 표식을 바꿀 때 : `DOCK_TARGET="빨강 삼각형" bash run_all.sh` (기본 `초록 원형`)
- 강의자료가 다른 곳에 있을 때 : `COURSE_DIR=<60-텀프로젝트 폴더> bash run_all.sh`
- 로그 : `~/tp_logs/` (가제보 · 인지 노드 출력, 인지가 본 장면 `img_*/*.png`, 인지 기록 `percep_*.csv`)

ROS 2 쪽은 **인지만** 한다 — 노드는 제어명령(추력 · 속도 · 선수각)을 하나도 내지 않는다.

| 노드 | 받는 것 | 내는 것 (std_msgs/Float64) |
|---|---|---|
| `tp_perception_node.py` | 전방 카메라 · 오도메트리 · `/tp/mode` | `/tp/dock_bay` 지정 표식 베이 · `/tp/search_dir` 탐색 선회 방향 · `/tp/gate_brg` 게이트 방위 |
| `tp_obstacle_node.py` | 3D 라이다 | `/tp/obs_min` 앞쪽 최근접 거리 |

---

## 2. Simulink 실행 방법 (Windows MATLAB R2024b)

필요한 툴박스 : Simulink · Stateflow · ROS Toolbox · Mapping Toolbox

```matlab
cd('\\wsl.localhost\Ubuntu-22.04\home\<사용자>\<저장소 폴더>')
setup          % 경로 · 설정 · (없으면) 모델 생성 · TP_auto_vrx 열기
```

열린 `TP_auto_vrx` 모델에서 **Run**.

1. 콜백이 Domain ID · 토픽 · 인지 노드 · RTF 를 확인한다 (약 10 초).
2. GCS 창이 뜬다 — 모니터링 전용, 조종 입력 없음 (규정 4.2(12)).
3. 배가 출발선에서 종료 게이트까지 혼자 간다 (약 8 분).
4. GCS 에 `모드 13 : Finish` 가 뜨면 **Stop** (안 누르면 900 초 = 규정 제한시간에 스스로 멈춘다).

| 명령 | 언제 |
|---|---|
| `setup` | MATLAB 을 새로 켰을 때 |
| `setup rebuild` | `matlab/build_tp_auto.m` 이나 `matlab/blocks/*.m` 을 고쳤을 때 (모델을 다시 만든다) |
| `setup offline` | 가제보 없이 임무 흐름만 볼 때 (운동방정식 + 정답 인지, 빨리 감기) |

설정값(경로 · 이득 · 속도)은 `matlab/TP_auto_setup.m` 에서 고친다. 이것만 고쳤으면 다시 만들 필요 없이 Run.

---

## 3. 결과 확인 — 사전 점검 (스스로 평가한 점수)

Stop 하면 **사전 점검 결과** 창이 뜬다. 요구조건 4 장의 배점 규칙을 그대로 옮긴 팀 자체 점검이다.

- A1~A6 구간 완수 · B1~B4 완주·방식 · D4~D7 성능 · 접촉 · 예상 임무점수 · 구간 시각
- 같은 내용이 `runs/run_<날짜_시각>_TP_auto_vrx.txt` 에 남는다
- 다시 보기 : `TP_score(TP_last, true)`
- 5 회 집계 (평균 ± 표준편차, 성공률) : `TP_trials`
- C 구현 방식 · D1~D3 화면 · E 제출물은 사람이 보는 항목이라 자동 점검에 없다 — PPT 마지막 장 채점표에 함께 적는다

---

## 4. 파일별 기능 정리

| 경로 | 무엇 |
|---|---|
| `setup.m` | MATLAB 준비 — 경로 · 설정값을 올리고, 모델이 없으면 만들고, `TP_auto_vrx` 를 연다 |
| `run_all.sh` | ROS 2 쪽 한 번에 띄우기 — 가제보 · 배 풀기 · 인지 노드 둘 |
| `stop.sh` | 가제보 · 브리지 · 인지 노드를 확실히 끈다 (남은 `gz sim` 까지) |
| `.gitignore` | MATLAB 이 저절로 만드는 파일(`slprj/` · `*.slxc`)과 큰 기록(`runs/*.mat`)을 저장소에서 뺀다 |
| `matlab/TP_auto_vrx.slx` | **가제보용 모델** — Mission(Stateflow) → Guidance → Control → Allocation → Thrusters, Navigation · Perception · GCS |
| `matlab/TP_auto_offline.slx` | 가제보 없이 도는 쌍둥이 모델 — Thrusters·가제보·Navigation 대신 운동방정식, 인지 대신 정답 |
| `matlab/build_tp_auto.m` | 위 두 모델을 처음부터 만드는 스크립트 (모델이 깨지면 `setup rebuild`) |
| `matlab/TP_auto_setup.m` | 설정값 전부 — 경로표 · 정지점 · 제어 이득 · 속도 · 판정 문턱 · 지정 표식 |
| `matlab/TP_course.m` | 코스 좌표의 원본 (NED) — 게이트 · WP · 도크 · 탐색 부표 · 장애물. 월드 SDF 에서 옮김 |
| `matlab/TP_auto_init.m` | Run 할 때 먼저 도는 콜백 — 설정 · ROS 토픽 · 인지 노드 · RTF 확인, GCS 창 세우기 |
| `matlab/TP_auto_stop.m` | Stop 할 때 도는 콜백 — 추력 0, 사전 점검, 결과 창 · `runs/` 기록 |
| `matlab/TP_gcs_auto.m` | GCS — 위성지도 · 임무 상태판(현재 모드) · 명령 대비 실제 플롯 넷(D4~D7) |
| `matlab/TP_score.m` | 사전 점검 — 한 시행의 예상 점수 (요구조건 4 장 규칙) |
| `matlab/TP_trials.m` | 반복 시행 집계표 — 평균 ± 표준편차, 성공률 |
| `matlab/blocks/PathLOS.m` | 유도 — 경로 추종 LOS (게이트 · 탐색 이동 · WP2 이동 · 장애물), 탐색 부표 접선 진입 |
| `matlab/blocks/OrbitVF.m` | 유도 — 부표 중심 벡터필드 로이터링, 바퀴 수 |
| `matlab/blocks/StationRef.m` | 유도 — 정지점 (위치유지 · 도킹 접근 · 옆걸음 · 종료), 위치유지 판정 |
| `matlab/blocks/RefSelect.m` | 유도 — 모드에 맞는 기준값 고르기 |
| `matlab/blocks/OuterLoop.m` | 제어 — 바깥 고리 (위치 오차 → 속도 지령) |
| `matlab/blocks/PercepFresh.m` | 인지 받기 (가제보 모델) — ROS 2 인지 값 중 오래된 것을 버림 |
| `matlab/blocks/PercepSim.m` | 가짜 인지 (오프라인 모델) — 정답 · 가상 라이다 |
| `ros/tp_perception_node.py` | 카메라 인지 — 게이트 방위 · 지정 표식 베이 · 탐색 부표 색 → 선회 방향 |
| `ros/tp_obstacle_node.py` | 라이다 인지 — 앞쪽 최근접 거리 |
| `ros/tp_percep.py` | 강의 제공 공용부 (색 문턱 · 덩어리 · 방위) — 그대로 가져옴 |
| `runs/` | 시행 기록 — 점검표 글(`run_*.txt`) · 집계(`trials.csv`). 기록 전부(`run_*.mat`)는 용량 때문에 저장소에 넣지 않음 |
| `docs/` | 발표 PPT · Simulink 화면 캡처 (최상위 · 유도 · 제어 · 추력배분 · Stateflow) |
| `videos/` | 연속 완주 녹화 (왼쪽 가제보 · 오른쪽 GCS, 배속 표기) |

---

## 5. 시스템 구조

```
            ┌──────────── Simulink (Windows) ─────────────────────────────────────────┐
 /tp/*  ──► │ Perception ─┐                                                          │
 GPS·Odom ► │ Navigation ─┼─► Mission ─► Guidance ─► Control ─► Allocation ─► Thrusters ├─► /wamv/thrusters/{left,right,bow}/thrust
            │             └──(태그)──────────▲ 판정 깃발 (done · at_pt · hold_ok · exit_ok)│
            │ GCS (모니터링) · Logging · ModePub ─► /tp/mode                            │
            └──────────────────────────────────────────────────────────────────────────┘
            ┌──────────── ROS 2 (WSL) — 인지만 ───────────────────────────────────────┐
            │ tp_perception_node : 카메라 → /tp/gate_brg · /tp/dock_bay · /tp/search_dir │
            │ tp_obstacle_node   : 라이다 → /tp/obs_min                                  │
            └──────────────────────────────────────────────────────────────────────────┘
```

### Mission: Stateflow 상태 (모드 번호 = GCS 에 뜨는 번호)

| 모드 | 상태 | 하는 일 | 다음으로 가는 조건 |
|---|---|---|---|
| 0 | Init | 센서 값을 기다린다 | `valid` |
| 1 | GateFollow | 게이트 6 개 중심을 LOS 로 지난다 | 경로 끝 (`done`) |
| 2 | HoldWP1 | WP1 부표 옆 3.5 m 에서 3 자유도 위치유지 | 5 m 안 · 0.08 m/s 이하로 5.5 초 (`hold_ok`) |
| 3 | DockLook | 표지판 셋을 12 m 앞에서 정면으로 본다 | 인지가 베이를 고름 + 정지 + 3 초. 25 초 안에 못 고르면 대체 베이(가운데) |
| 4 | DockApproach | 고른 베이 앞(북 17)으로 가서 선수를 서쪽(−90°)으로 | 정지 · 선수각 오차 2° 이내 |
| 5 | DockCrab | **순수 옆걸음**으로 베이 안(북 25.5)까지 | 정지 |
| 6 | DockStay | 베이 안에서 6 초 머문다 | 6 초 |
| 7 | DockExit | 옆걸음으로 빠져나온다 | 북 16.5 도착 |
| 8 | SearchGo | 다음 탐색 부표로 간다 (`sb` = 1 빨강, 2 초록, 3 노랑) | 부표 중심 9 m 안 → 선회 방향 `odir` 을 인지 값으로 정함 |
| 9 | SearchOrbit | 반경 6 m 벡터필드 선회. 빨강·초록은 우현(시계), 노랑은 좌현(반시계) | 1 바퀴를 채우고, 다음 목적지 쪽에서 빠짐 |
| 10 | WP2Go | 노랑에서 WP2 로 (장애물 진입 게이트 앞을 피해서) | 경로 끝 |
| 11 | HoldWP2 | WP2 부표 옆에서 위치유지 | `hold_ok` |
| 12 | ObstacleRun | 차단벽 넷 사이 길을 LOS 로 지난다. 라이다 거리로 감속 | 종료 게이트 지나 끝점 |
| 13 | Finish | 종료 게이트 뒤에서 위치유지 | — |

### Guidance · Control

- `PathLOS`: 경로 여섯 개 중 모드에 맞는 것을 LOS 로 따라간다 (5주차). 지나가는 점은 거리 또는 진행거리로 넘긴다.
- `OrbitVF`: 벡터필드 로이터링(7주차)과 바퀴 수(8주차)를 맡는다.
- `StationRef`: 정지점마다 북·동·선수각과 속도 한계를 정한다 (6·8주차 BerthRef). 위치유지 판정도 여기서 한다.
- `RefSelect`: 모드에 맞는 기준값을 고른다. 판단은 하지 않는다.
- `Control`
  - 바깥 고리: 위치 P. 정지점 모드에서만 켠다.
  - 안쪽 고리: 전후 PI, 횡 PI, 선수각 P–D. PI 는 이산 PID 블록이다. 횡 PI 는 정지점 모드가 아니면 적분기를 0 으로 리셋한다.
- `Allocation`: 6주차 배분식. 선수추진기 모멘트는 선미 추진기가 되받는다.

### 인지 (ROS 2): 제어를 하지 않는다

| 토픽 | 언제 | 값 |
|---|---|---|
| `/tp/dock_bay` | 모드 3~7 | 지정 표식(색 **과** 모양)이 있는 베이의 동 [m]. 표가 6 개 넘게 모이고 다른 베이의 두 배 이상일 때 정한다 |
| `/tp/search_dir` | 모드 8 | 앞 ±20° 안 가장 큰 부표의 색(최근 5 장 다수결) → +1 우현 / −1 좌현 (규정 5.2(6)) |
| `/tp/obs_min` | 늘 | 라이다 앞쪽 ±40° 안 최근접 거리. 수면 반사와 자기 배는 뺀다 |
| `/tp/gate_brg` | 모드 1 | 게이트 통과 방위 (기록용) |

Simulink 의 `PercepFresh` 는 1 초 넘게 오래된 값을 버린다. 인지가 없으면 대체값으로 간다: 베이는 가운데, 방향은 규정표, 감속은 끔.

인지가 무엇을 보았는지는 `~/tp_logs/percep_*.csv` 와 `~/tp_logs/img_*/*.png` 에 남는다. 이것이 색을 맞게 읽었다는 증거다.

---

## 6. 요구조건 대응

| 항목 | 어디서 | 확인하는 법 |
|---|---|---|
| A1~A6 구간 완수 | Mission + Guidance | Stop 뒤 점수표, `TP_score` |
| B1 연속 완주 | 한 번의 Run | 녹화 (9 번) |
| B2 3 색 선회 | SearchGo/Orbit × 3 | 점수표의 바퀴 수 (+ 시계) |
| B3 순수 옆걸음 | DockCrab · DockExit (선수 −90° 고정, 전후 ≤ 0.15 m/s, 횡 0.4 m/s) | 점수표의 자세오차 · \|u\| · \|v\|>0.3 지속 시간 |
| B4 제한시간 | — | 점수표의 완료 시간 |
| C1 Stateflow | `Mission/MissionFSM` | 차트, `log_tp` 의 16 번 열(mode) |
| C2 Simulink 제어 | `Guidance` · `Control` · `Allocation` | 파이썬에는 PID · 추력 계산이 없다 |
| C3 3 추진기 | `Thrusters` | left · right · bow 세 토픽 |
| D1~D3 GCS | `TP_gcs_auto.m` | 지도 · 선체 · 모드 이름 |
| D4~D7 실시간 플롯 | `TP_gcs_auto.m` 오른쪽 넷 | 제목에 실시간 RMS 와 문턱 |
| E1~E2 재현 | `run_all.sh` · `setup.m` | 다른 계정에서 `git clone` 부터 해 볼 것 |
| 실격 방지 | 장애물 길은 가상경계선 안 3 m 이상, GCS 가 이탈을 표시 | 점수표의 경계 |

---

## 7. 반복 5 회와 집계 (C1 · 보고서)

시행마다 가제보를 새로 띄운다. 연속 주행은 출발선에서 시작해야 한다.

```bash
bash stop.sh && bash run_all.sh      # WSL
```
```matlab
% MATLAB : Run → 종료 게이트 뒤에서 멈추면 Stop → 다섯 번 되풀이
TP_trials                            % 평균 ± 표준편차, 성공률
```

- 동기 점검 `k = RTF / 모델 빠르기` 가 1.08 을 넘는 시행은 집계에서 뺀다. Stop 뒤에 찍히고, 수동 조종 실습과 같은 기준이다.
- 실패 시행도 지우지 않는다. 보고서의 실패 분석(원인별 분류, 상위 셋 대책)에 쓴다.

## 8. 녹화 — 왼쪽 가제보 · 오른쪽 GCS (녹화 지침 4 장과 같은 절차)

```bash
MODE=shot bash run_all.sh                                          # 터미널 1
cd ~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang && export GZ_PARTITION=hy1 && bash view.sh -- -31 -6 90 -31 -6 0
cd ~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트/TP_manual && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 && source /opt/ros/humble/setup.bash && python3 rec_gazebo.py --out ~/tp_rec --every 1.0 --max-sec 900
```
```matlab
setappdata(0, 'TP_rec', struct('dir', 'C:\tmp\rec_gcs', 'every', 2))   % Run 전에
% Run → 끝나면
rmappdata(0, 'TP_rec')
```
```bash
touch ~/tp_rec/STOP && mkdir -p /mnt/c/tmp/rec_gz && cp ~/tp_rec/* /mnt/c/tmp/rec_gz/
```
```matlab
addpath('<강의자료>\60-텀프로젝트\TP_manual')
TP_make_video('C:\tmp\rec_gz', 'C:\tmp\rec_gcs', '', struct('crop', [430 48 970 932], 'speed', 8))
```

## 9. 고칠 자리 (`matlab/TP_auto_setup.m`)

| 증상 | 고칠 값 |
|---|---|
| 게이트에서 선수가 늦게 돈다 / 출렁인다 | `Kp_psi`, `Kd_psi` (지금 1000 / 400. 출렁이면 `Kd_psi` 600) |
| 위치유지가 5 초를 못 채운다 | `Kp_x`, `Kp_y`, `u_hold`, `v_hold` |
| 옆걸음 중 전후 속도가 0.25 를 넘는다 | `u_crab` (지금 0.15) |
| 장애물 끝에서 너무 붙는다 | `PATH_U(6)`, `obs_slow`, `obs_scale` |
| 표식을 못 고른다 | `run_all.sh` 의 `DOCK_TARGET`, 노드의 `--votes` · `--min-area`, `dock_look_max` |
| 동기 점검 k 가 1.08 초과 | `animate_every` 를 1.0 으로 |

블록 코드(`matlab/blocks/*.m`)나 빌더를 고쳤으면 `setup rebuild` 를 친다.

## 10. 확인한 범위

가제보(해양누리 · lite) 시행 — 자체 점검 기준 (`runs/` 의 기록)

| 시행 | 예상 A | 예상 B | 완료 시간 | 접촉 | 선체 최소 여유 | 바꾼 것 |
|---|---|---|---|---|---|---|
| 2026-12-05 15:52 | 40 / 40 | 19 / 20 | 458.8 s | 0 | 0.73 m (탐색 진입) · 장애물 벽 0.82 m | — |
| 2026-12-05 16:37 | 40 / 40 | 19 / 20 | 491.2 s | 0 | 0.81 m (4 번 게이트) · 장애물 벽 1.61 m | 탐색 접선 진입, 장애물 꺾임 감속, 도킹 1 초 확인 |

오프라인 점검

- 임무 로직 전체(상태 전이 · 경로 · 정지점 · 궤도 · 옆걸음 · 감속)는 같은 계수의 3 자유도 운동방정식으로 오프라인 점검을 했다. 결과는 다음과 같다.
  - 7 구간 완주 약 450 s, 접촉 0 회 (선체 최소 여유 1.0 m)
  - 게이트 6/6, 옆걸음 자세오차 ≤ 1.6°, |u| ≤ 0.11 m/s, |v| > 0.3 m/s 20 s
- 가제보에서의 결과(파도 · 추진기 지연 · 실제 인지)는 이 저장소의 `runs/` 와 보고서에 적는다.
