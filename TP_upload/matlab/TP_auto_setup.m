%% TP_auto_setup.m — 자율 임무 모델의 설정값 (오프라인 · VRX 공용)
%
%   모델의 InitFcn(TP_auto_init) 이 Run 을 누를 때마다 이 파일을 돌린다.
%   **값은 이 파일에서 고친다.** 명령창에서 고친 값은 다음 Run 에 덮인다.
%
%   좌표 규약 (과목 공통)
%     NED — 북이 x, 동이 y.  코드 이름 x_n(북) · y_n(동).  psi 는 북에서 시계방향 +
%     N 은 요 모멘트에만 쓴다
%
%   코스 좌표의 원본은 TP_course.m 하나다. 여기서는 그 표로 유도용 경로·정지점을 만든다.

C_tp = TP_course();

%% 1. 시간
Ts_tp    = 0.05;        % 제어·통신 주기 [s] (20 Hz — GPS 가 약 20 Hz 로 온다)
T_end_tp = 900;         % 최대 실행 시간 [s] = 규정 제한시간 15 분

%% 2. 월드 원점 — 3·15 해양누리공원 앞 수역 (TP_haeyang/haeyang_points.m 과 같은 값)
lat0_tp = 35.1862095;
lon0_tp = 128.5665903;
d_gps   = 0.85;         % GPS 안테나가 선체 중심 뒤 0.85 m (요구조건 7-1 절)

%% 3. 추진기 — 선미 좌·우 + 선수추진기 (6주차 W06_setup.m 과 같은 값)
half_beam = 1.027135;   % 선미 추진기 좌우 반폭 b [m]
l_bow     = 0.75;       % 선수추진기의 앞쪽 거리 l3 [m]
F_max     = 500;        % 선미 추진기 한계 [N]
F_bow_max = 250;        % 선수추진기 한계 [N]
alloc_prm = [half_beam; l_bow; F_max; F_bow_max];
N_max     = 2*F_max*half_beam + F_bow_max*l_bow;     % 요 모멘트 한계 [N m]

%% 4. 제어 이득 — 8주차 W08_dock_setup.m 과 같은 값 (구조도 같다)
Kp_psi = 1000;  Kd_psi = 400;      % 선수각 P–D        [N m / rad], [N m / (rad/s)]
%   ↑ 8주차의 400 / 200 에서 올렸다. 게이트 S 자(5.5 m 마다 25°)를 400 으로 돌면 선수가 늦게 돌아
%     4 번 게이트에서 선체 모서리가 빨강 부표에 닿았다 (오프라인 : 여유 −0.3 m → 1.3 m).
%     감쇠비는 (Nr + Kd)/(2 sqrt(Kp Izz)) = 1200/1616 = 0.74 로 400/200 (0.98) 보다 조금 낮다.
%     가제보에서 선수각이 출렁이면 Kd_psi 를 600 으로 올린다
Kp_u   = 300;   Ki_u   = 100;      % 전후 속도 PI      [N / (m/s)]
Kp_v   = 300;   Ki_v   = 100;      % 횡 속도 PI (선수추진기)
Kp_x   = 0.4;   Kp_y   = 0.4;      % 위치 P (외부 고리) [(m/s) / m]

%% 5. 유도 — 경로표
%   경로 하나 = 지나갈 점들 [북 동].  첫 점 앞에는 그 모드에 들어선 순간의 배 자리가 붙는다.
%   경로 번호
%     1  항로추종 — 게이트 6 개 중심 → WP1 링 앞
%     2  도크 → 빨강 부표 (도크 서쪽 모서리를 돌아서)
%     3  → 초록 부표          4  → 노랑 부표
%     5  노랑 → WP2 (장애물 진입 게이트 앞을 피해서)
%     6  장애물 구간 — passable.py 가 선체 사각형으로 밀어 본 길 → 종료 게이트 → 정지점
P = cell(6, 1);
P{1} = [C_tp.gate(:, 1:2); 7.0 -3.5];
P{2} = [17.0 -17.0; C_tp.search(1, :)];
P{3} = C_tp.search(2, :);
P{4} = C_tp.search(3, :);
P{5} = [-1.0 -26.0; -9.0 -25.5];          % WP2 부표(동 -20)에서 5 m 넘게 서쪽으로 내려온다
obs_path_en = [ ...                           % (동, 북) — TP_manual/TP_mission.m 의 장애물 길과 같다
 -25.59 -15.00; -28.59 -15.00; -31.42 -15.40; -34.02 -16.37; -36.61 -17.36; -38.57 -19.40
 -39.27 -22.11; -39.22 -25.06; -39.11 -28.02; -39.10 -31.01; -39.42 -33.88; -41.11 -36.15
 -43.68 -37.17; -46.46 -36.68; -48.50 -34.74; -49.26 -32.05; -49.24 -29.10; -49.19 -26.12
 -49.12 -23.15; -49.38 -20.27; -50.98 -17.95; -53.52 -16.84; -56.32 -17.25; -58.42 -19.13
 -59.26 -21.78; -59.25 -24.74; -59.19 -27.72; -59.05 -30.66; -59.23 -33.54; -60.73 -35.92
 -63.22 -37.13; -65.95 -37.80; -68.51 -38.85; -71.45 -39.00];
P{6} = [obs_path_en(:, 2), obs_path_en(:, 1); -39.0 -74.0];

NP = 40;                                      % 경로 한 줄에 들어갈 최대 점 수 (Simulink 는 고정 크기)
PATH_X = nan(6, NP);   PATH_Y = nan(6, NP);   PATH_N = zeros(6, 1);
for k = 1:6
    n = size(P{k}, 1);
    PATH_X(k, 1:n) = P{k}(:, 1).';
    PATH_Y(k, 1:n) = P{k}(:, 2).';
    PATH_N(k) = n;
end
%                1     2     3     4     5     6
PATH_U   = [   1.0   1.5   1.5   1.5   1.2   0.9 ].';   % 경로 속도 [m/s]
PATH_D   = [   5.0   6.0   6.0   6.0   4.0   4.5 ].';   % LOS 전방거리 Delta [m]
%   ↑ 장애물(6) 을 1.0 m/s · 3.5 m 에서 내렸다. 2026-12-05 가제보 시행에서 벽 끝을 돌고 바깥으로 밀린 뒤
%     LOS 가 선수를 20° 꺾어 되돌아오느라 선미가 벽 쪽으로 돌아 여유가 0.82 m 까지 줄었다
%   경로가 끝나는 판정 거리 [m] — 1 · 5 · 6 은 마지막 점에서,  2~4 는 부표 중심에서 (궤도 반경 + 이 값)
PATH_R   = [   2.5   1.5   1.5   1.5   2.5   1.5 ].';
corner_prm = [0.5 5.0 20*pi/180];   % 장애물 경로 — 꺾이는 점 앞 5 m 안, 꺾임 20° 넘으면 0.5 m/s 로
R_sw     = 2.0;     % 지나가는 점 — 이 거리 안이거나 진행거리로 그 점을 넘으면 다음 점 [m]

%% 6. 정지점 (위치유지 · 도킹 · 종료) — [북 동 선수각]
%   위치유지점은 부표 **한가운데가 아니다**. 그 자리에 주황 부표(반지름 0.5 m)가 떠 있다.
%   부표 옆 3.5 m (링 안, 선체가 부표를 비켜 나란히 서는 자리)에 세운다.
H1      = [10.0  -3.5  0];                    % WP1 — 부표 서쪽, 선수 북
LOOK    = [17.0   0.0  0];                    % 도크 표지판 셋을 12.4 m 앞에서 정면으로 본다
psi_dock = -pi/2;                             % 도킹 자세 — 선수 서쪽, **우현이 베이 쪽(북)**
N_app   = 17.0;                               % 접근점 북 (베이 입구 22.5 m 앞)
N_berth = 25.5;                               % 접안점 북 (베이 안 — 뒷벽까지 2.8 m)
N_exit  = 16.5;                               % 옆걸음으로 빠져나온 점
H2      = [-14.0 -24.0  pi];                  % WP2 — 부표 서쪽 4 m, 선수 남 (서쪽으로 돌 때 선미가 부표를 비킨다)
FIN     = [-39.0 -75.0 -pi/2];                % 종료 게이트를 지나 멈출 점
%   정지점 표 STA = [북 동 선수각 u_lim v_lim]  (모드 번호 순 — 아래 7 절 표의 모드와 같다)
u_hold = 0.8;   v_hold = 0.5;                 % 위치유지·이동 때의 속도 한계 [m/s]
u_crab = 0.15;  v_crab = 0.40;                % 옆걸음 — 전후 0.25 m/s 문턱(B3) 아래, 횡 0.3 m/s 를 넘게
STA_P = [H1     u_hold v_hold                 %  2 HoldWP1
         LOOK   u_hold 0.3                    %  3 DockLook (북으로 먼저 — StationRef)
         N_app   NaN psi_dock u_hold v_hold   %  4 DockApproach  (동은 고른 베이)
         N_berth NaN psi_dock u_crab v_crab   %  5 DockCrab
         N_berth NaN psi_dock u_crab v_crab   %  6 DockStay
         N_exit  NaN psi_dock u_crab v_crab   %  7 DockExit
         H2     u_hold v_hold                 % 11 HoldWP2
         FIN    u_hold v_hold];               % 13 Finish
R_at   = 0.6;       % 정지점 도착 [m]
U_at   = 0.12;      % 정지점 도착 때 속력 [m/s]
E_at   = 2*pi/180;  % 정지점 도착 때 선수각 오차 [rad] — 옆걸음을 5° 문턱(B3) 한참 안에서 시작하게
R_exit = 1.0;       % 옆걸음으로 빠져나올 때는 여유 있게
at_hold = 1.0;      % 정지점 조건을 이만큼 [s] 이어 가야 도착 — 순간 통과로 옆걸음을 비뚤게 시작하지 않게

%% 7. 위치유지 판정 (안쪽 판정은 규정보다 빡빡하게 — 바깥 채점이 확실히 통과하게)
hold_prm  = [C_tp.wp(1,:) C_tp.wp(2,:) 4.6 0.08 5.5];   % [WP1북 WP1동 WP2북 WP2동 반경 속력 시간]
hold_radius = C_tp.hold_R;   hold_speed = C_tp.hold_U;   hold_time = C_tp.hold_T;   % 채점·GCS 기준

%% 8. 탐색 — 벡터필드 로이터링 (7주차)
ORB_C      = C_tp.search;                     % 궤도 중심 3 개
orbit_r    = 6.0;                             % 궤도 반경 [m]  (부표 0.75 + 선체 반길이 2.45 보다 넉넉히)
orbit_pc   = 0.35;                            % 벡터필드 모양 계수의 크기 (부호는 선회 방향)
orbit_u    = 1.2;                             % 궤도 속도 [m/s]
orbit_turns = 1.02;                           % 요구 바퀴 수 (규정 : 1 회전 + 여유)
%  바퀴를 다 돈 뒤 **다음 목적지 쪽** 에서 빠져나온다 — 반대쪽에서 나오면 부표를 가로지른다
ORB_NEXT   = [C_tp.search(2,:); C_tp.search(3,:); P{5}(1,:)];
search_def = C_tp.search_dir;                 % 인지가 없을 때의 규정표 (빨강·초록 +1, 노랑 -1)
orbit_exit = [-100 20]*pi/180;                % 다음 목적지가 접선에서 바깥쪽 100° ~ 안쪽 20° 사이일 때 빠진다

%% 9. 장애물 — 라이다 최근접 거리로 속도를 줄인다 (회피 길은 6 번 경로)
obs_slow  = 4.5;    % 이 거리 [m] 안에 무엇이 있으면 줄이기 시작
obs_stop  = 2.2;    % 이 거리에서 가장 느리게
obs_scale = 0.35;   % 가장 느릴 때 경로 속도의 몇 배
obs_fov   = 40;     % 앞쪽 반각 [deg] — 라이다 노드(tp_obstacle_node.py)와 같은 값
gov_prm   = [obs_slow obs_stop obs_scale];

%% 10. 도킹 — 지정 표식 (경기 전에 주어진다)
%   ROS 쪽 인지 노드에도 같은 것을 준다 :  DOCK_TARGET="초록 원형" bash run_all.sh
dock_target = {'초록', '원형'};
dock_look_min = 3.0;     % 표지판을 적어도 이만큼 [s] 본 뒤에 고른다
dock_look_max = 25.0;    % 이만큼 보고도 못 고르면 대체 베이로 (로그에 남긴다)
dock_bay_fb   = 0.0;     % 대체 베이의 동 [m] (가운데)
k_tgt = find(strcmp(C_tp.bay_mark(:,1), dock_target{1}) & strcmp(C_tp.bay_mark(:,2), dock_target{2}), 1);
if isempty(k_tgt), k_tgt = 2; end
dock_truth_e = C_tp.bay_e(k_tgt);            % 오프라인 모델의 "인지 결과" 와 채점의 정답

%% 11. 오프라인 가상 센서 — 장애물 원 목록 (가상 라이다)
OBS_C = C_tp.obs(:, 1:3);

%% 12. 모드 이름 — Stateflow 상태 이름과 **같은 순서** (GCS 가 글자로 보인다, D3)
mode_names = {'Init', 'GateFollow', 'HoldWP1', 'DockLook', 'DockApproach', 'DockCrab', ...
              'DockStay', 'DockExit', 'SearchGo', 'SearchOrbit', 'WP2Go', 'HoldWP2', ...
              'ObstacleRun', 'Finish'};          % 모드 번호 0 ~ 13

%% 13. 오프라인 운동모델 (6주차 W06_setup.m 7절과 같은 값)
m_usv = 226.5;   Izz = 653;
Xu = 100;  Xuu = 150;   Yv = 100;  Yvv = 100;   Nr = 800;  Nrr = 800;
usv_p = [m_usv; Izz; Xu; Xuu; Yv; Yvv; Nr; Nrr; half_beam; l_bow];
x0_tp = [0; 0; 0; C_tp.start(1); C_tp.start(2); 0];      % [u v r x_n y_n psi]

%% 14. GCS 화면
animate       = 1;
animate_every = 0.5;    % 다시 그리는 간격 [s] (가제보에서는 init 이 0.5 이상으로 올린다)
gcs_window    = 120;    % 그래프 시간 폭 [s]
boat_scale    = 2.0;
gcs_view      = [-55 40 -85 25];     % [북최소 북최대 동최소 동최대]
basemap_name  = 'satellite';

%% 15. ROS
ros_domain_id = '7';

clear P k n NP obs_path_en k_tgt
