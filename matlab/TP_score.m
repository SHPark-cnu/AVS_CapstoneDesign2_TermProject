function R = TP_score(S, verbose)
%TP_SCORE  한 시행의 **사전 점검** — 요구조건 4 장의 배점 규칙으로 예상 점수를 낸다
%
%   공식 채점은 교수님이 한다. 이 함수는 팀이 시행마다 "이 주행이면 몇 점쯤인가" 를
%   스스로 점검하고, 발표·보고서에 그 근거(시행별 예상 점수 · 5 회 집계)를 남기려고 쓴다.
%
%   R = TP_score(S)          S = TP_gcs_auto('result')  또는  load('runs/run_*.mat', 'S')
%   R = TP_score(S, true)    표를 찍는다
%
%   스스로 매길 수 있는 것만 매긴다 — A(구간 완수) · B(완주·방식) · D4~D7 성능 · 임무점수.
%   C(구현 방식) · D1~D3 · E(제출물) 은 사람이 본다 (README 의 점검표).
%
%   판정 규칙 (요구조건 3 · 4 장)
%     게이트     북 좌표를 북쪽으로 넘는 순간, 동쪽이 두 부표 사이 (참값 위치)    순서가 어긋나면 불통과
%     위치유지   부표 중심 5 m 안 진입 2 점 + 0.1 m/s 이하로 5 초 2 점 (GPS 위치)
%     도킹       고른 베이 = 지정 표식의 베이 4 점 + 베이 안에서 2 초 넘게 정지 4 점
%     탐색       색마다 부표 중심으로 1 바퀴 2 점 + 규정 방향 1 점  (빨강·초록 시계, 노랑 반시계)
%     장애물     무접촉 9 점, 접촉 1 회당 −3.  가상경계선 이탈은 실격(시행 0 점)
%     접촉       선체 사각형(4.9 × 2.46 m)이 장애물 원에 닿은 횟수 (참값 위치)
%     임무점수   완료 시간(초) + 접촉 × 30 초.  낮을수록 좋다

if nargin < 2, verbose = false; end
C = TP_course();
t = S.t - S.t(1);
x = S.x_true;   y = S.y_true;   md = round(S.mode);
U = hypot(S.u, S.v);
R = struct();

%% 끝 시각 — 종료 게이트(동 -70)를 서쪽으로 넘는 순간
k = find(md >= 12 & [false; y(1:end-1) > -70 & y(2:end) <= -70], 1);
if isempty(k)
    R.t_finish = NaN;   R.finished = false;
else
    R.t_finish = t(k);  R.finished = abs(x(k) - mean(C.gate_out(:,1))) <= 5 - C.gate_r;
end

%% A1 게이트
gp = false(1, 6);   gk = 1;
for i = 2:numel(t)
    if gk > 6, break; end
    if x(i-1) < C.gate(gk, 1) && x(i) >= C.gate(gk, 1)
        gp(gk) = abs(y(i) - C.gate(gk, 2)) <= C.gate(gk, 3) - C.gate_r;
        gk = gk + 1;
    end
end
R.gates = gp;   R.A1 = sum(gp);

%% A2 · A3 위치유지
for w = 1:2
    d = hypot(S.x_n - C.wp(w, 1), S.y_n - C.wp(w, 2));
    inr = d <= C.hold_R;
    ok = inr & U <= C.hold_U;
    run = 0;   best = 0;
    for i = 2:numel(t)
        if ok(i), run = run + (t(i) - t(i-1)); else, run = 0; end
        best = max(best, run);
    end
    R.hold_in(w) = any(inr);   R.hold_ok(w) = best >= C.hold_T;   R.hold_best(w) = best;
end
R.A2 = 2*R.hold_in(1) + 2*R.hold_ok(1);
R.A3 = 2*R.hold_in(2) + 2*R.hold_ok(2);

%% A4 도킹
truth = base_or('dock_truth_e', NaN);
k5 = find(md == 5, 1);
if isempty(k5), R.bay_sel = NaN; else, R.bay_sel = S.bay_sel(k5); end
R.bay_right = ~isnan(truth) && abs(R.bay_sel - truth) < 1;
inbay = x >= C.bay_in + C.boat_B/2 - 0.3 & x <= C.bay_back - C.boat_B/2 + 0.3 & ...
        abs(y - R.bay_sel) <= C.bay_hw - C.boat_L/2 + 0.3 & U <= 0.1;
run = 0;   best = 0;
for i = 2:numel(t)
    if inbay(i), run = run + (t(i) - t(i-1)); else, run = 0; end
    best = max(best, run);
end
R.bay_stay = best;
R.A4 = 4*R.bay_right + 4*(best >= 2);

%% A5 탐색 — 궤도 모드 동안 부표 중심각을 쌓는다
R.turns = zeros(1, 3);
for b = 1:3
    kk = find(md == 9 & round(S.sb) == b);
    if numel(kk) < 2, continue; end
    th = atan2(y(kk) - C.search(b, 2), x(kk) - C.search(b, 1));
    dth = diff(th);   dth = atan2(sin(dth), cos(dth));
    R.turns(b) = sum(dth)/(2*pi);              % + 시계, − 반시계
end
R.search_round = abs(R.turns) >= 1;
R.search_dir   = R.search_round & sign(R.turns) == C.search_dir;
R.A5 = sum(2*R.search_round + R.search_dir);

%% A6 장애물 · 접촉
[R.ncontact, R.contact_t, R.cmin] = contacts(C, t, x, y, S.psi);
in_obs = md >= 12 & y <= C.box(4) + 1 & y >= C.box(3) - 1;
R.ncontact_obs = sum(ismember(R.contact_t, t(in_obs)));
R.boxout = any(md == 12 & y < C.box(4) & y > C.box(3) & (x < C.box(1) | x > C.box(2)));
R.A6 = max(0, 9 - 3*R.ncontact_obs) * R.finished;

%% B
R.B1 = 8*(R.A1 == 6 && all(R.hold_ok) && R.A4 == 8 && all(R.search_dir) && R.finished);
R.B2 = 4*all(R.search_dir);
crab = md == 5 | md == 7;
if any(crab)
    eh = atan2(sin(S.psi(crab) + pi/2), cos(S.psi(crab) + pi/2))*180/pi;
    R.crab_eh = max(abs(eh));   R.crab_u = max(abs(S.u(crab)));
    fast = abs(S.v) > 0.3 & crab;   run = 0;   best = 0;
    for i = 2:numel(t)
        if fast(i), run = run + (t(i) - t(i-1)); else, run = 0; end
        best = max(best, run);
    end
    R.crab_v = best;
    R.B3 = 2*(R.crab_eh <= 5) + 2*(R.crab_u <= 0.25) + 2*(R.crab_v >= 2);
else
    R.crab_eh = NaN;  R.crab_u = NaN;  R.crab_v = 0;  R.B3 = 0;
end
R.B4 = (R.t_finish <= 900) + (R.t_finish <= 450);
if isnan(R.t_finish), R.B4 = 0; end

%% D4 ~ D7 성능 (실시간 그리기 점수는 GCS 녹화로 사람이 본다)
R.rms = S.rms(:).';          % [선수각 rad, 전진 m/s, 횡 m/s, 위치 m]
R.D_perf = [R.rms(1)*180/pi <= 5, R.rms(2) <= 0.2, R.rms(3) <= 0.15, R.rms(4) <= 1.0];

%% 합계 (자동으로 매길 수 있는 몫)
R.A = R.A1 + R.A2 + R.A3 + R.A4 + R.A5 + R.A6;
R.B = R.B1 + R.B2 + R.B3 + R.B4;
R.mission_score = R.t_finish + 30*R.ncontact;
R.disqualified = R.boxout;
if R.disqualified, R.A = 0; R.B = 0; end
R.seg = segment_times(S, t);

if verbose, report(R); end
end

% =====================================================================
function [n, tc, cmin] = contacts(C, t, x, y, psi)
n = 0;   tc = [];   cmin = inf;   in = false;
O = C.obs;
for i = 1:numel(t)
    dx = O(:, 1) - x(i);   dy = O(:, 2) - y(i);
    near = abs(dx) < 12 & abs(dy) < 12;
    if ~any(near), continue; end
    c = cos(psi(i));   s = sin(psi(i));
    ex = c*dx(near) + s*dy(near);   ey = -s*dx(near) + c*dy(near);
    cl = min(hypot(max(abs(ex) - C.boat_L/2, 0), max(abs(ey) - C.boat_B/2, 0)) - O(near, 3));
    cmin = min(cmin, cl);
    if cl < 0 && ~in, n = n + 1; tc(end + 1) = t(i); in = true; %#ok<AGROW>
    elseif cl > 0.1, in = false;
    end
end
end

function seg = segment_times(S, t)
md = round(S.mode);
k = [1; find(diff(md) ~= 0) + 1];
seg = [md(k), t(k)];
end

function report(R)
names = {'Init','GateFollow','HoldWP1','DockLook','DockApproach','DockCrab','DockStay','DockExit', ...
         'SearchGo','SearchOrbit','WP2Go','HoldWP2','ObstacleRun','Finish'};
fprintf('\n========= 사전 점검 — 요구조건 4 장 규칙 기준 예상 점수 (공식 채점 아님) =========\n');
if R.disqualified, fprintf('  ** 실격 — 가상경계선 이탈 **\n'); end
fprintf('  A1 항로추종      %d / 6   (게이트 %s)\n', R.A1, mat2str(double(R.gates)));
fprintf('  A2 위치유지 WP1  %d / 4   (진입 %d, 5 초 정지 %d — 가장 길게 %.1f s)\n', R.A2, R.hold_in(1), R.hold_ok(1), R.hold_best(1));
fprintf('  A3 위치유지 WP2  %d / 4   (진입 %d, 5 초 정지 %d — 가장 길게 %.1f s)\n', R.A3, R.hold_in(2), R.hold_ok(2), R.hold_best(2));
fprintf('  A4 도킹          %d / 8   (고른 베이 동 %+.1f, 정답 %d, 베이 안 정지 %.1f s)\n', R.A4, R.bay_sel, R.bay_right, R.bay_stay);
fprintf('  A5 탐색          %d / 9   (바퀴 빨강 %+.2f · 초록 %+.2f · 노랑 %+.2f, + 시계)\n', R.A5, R.turns);
fprintf('  A6 장애물회피    %d / 9   (장애물 구간 접촉 %d)\n', R.A6, R.ncontact_obs);
fprintf('  ------------------------------- A 예상 %d / 40\n', R.A);
fprintf('  B1 전 임무 완주  %d / 8\n', R.B1);
fprintf('  B2 3 색 선회     %d / 4\n', R.B2);
fprintf('  B3 순수 옆걸음   %d / 6   (자세오차 최대 %.2f°, |u| 최대 %.3f m/s, |v|>0.3 연속 %.1f s)\n', R.B3, R.crab_eh, R.crab_u, R.crab_v);
fprintf('  B4 제한시간      %d / 2   (완료 %.1f s)\n', R.B4, R.t_finish);
fprintf('  ------------------------------- B 예상 %d / 20\n', R.B);
fprintf('  (C 구현 방식 · D1~D3 화면 · E 제출물은 사람이 보는 항목이라 여기서 매기지 않음)\n');
fprintf('  D4~D7 성능       선수각 %.2f° · 전진 %.3f · 횡 %.3f · 위치 %.3f m  →  %s\n', ...
        R.rms(1)*180/pi, R.rms(2), R.rms(3), R.rms(4), mat2str(double(R.D_perf)));
fprintf('  접촉 %d 회 (선체 최소 여유 %.2f m)\n', R.ncontact, R.cmin);
fprintf('  예상 임무점수 = %.1f s + %d × 30 = %.1f s  (낮을수록 좋음)\n', R.t_finish, R.ncontact, R.mission_score);
fprintf('  구간 시각 :');
for k = 2:size(R.seg, 1)
    m = R.seg(k, 1);
    if m + 1 <= numel(names), fprintf('  %s %.1f', names{m + 1}, R.seg(k, 2)); end
end
fprintf('\n=================================================\n');
end

function val = base_or(nm, def)
val = def;
try
    if evalin('base', sprintf('exist(''%s'',''var'')', nm)) == 1, val = evalin('base', nm); end
catch
end
end
