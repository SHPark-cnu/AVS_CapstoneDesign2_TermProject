function [x_ref, y_ref, psi_s, u_lim, v_lim, at_pt, hold_ok, hold_t] = StationRef( ...
         mode, bay, x, y, psi, u, v, STA_P, R_at, U_at, E_at, R_exit, hold_prm, Ts_tp, at_hold)
%#codegen
% 정지점 기준값 — 위치유지 · 도킹 · 종료에서 "어디에, 어느 선수각으로 설 것인가"
%   (8주차 BerthRef 의 접근점 → 옆걸음 → 접안을 모드 하나에 한 단계씩 나눈 것)
%
%   모드 → STA_P 의 줄
%     2 HoldWP1   3 DockLook   4 DockApproach   5 DockCrab   6 DockStay   7 DockExit
%     11 HoldWP2  13 Finish
%   STA_P = [북 동 선수각 u_lim v_lim].  동이 NaN 이면 고른 베이의 동(bay)을 쓴다
%
%   at_pt   정지점에 섰다 — 거리 < R_at (DockExit 는 R_exit) · 속력 < U_at · 선수각 오차 < E_at 를
%           at_hold 초 이어 감 (DockExit 는 바로).  잠깐 맞았다 넘어가면 옆걸음을 비뚤게 시작한다
%   hold_ok 위치유지 판정 — 부표 중심 hold_prm 반경 안 · 속력 이하를 hold_prm(7) 초 이어 감
%           hold_prm = [WP1북 WP1동 WP2북 WP2동 반경 속력 시간]  (규정보다 조금 빡빡하게 둔다)

persistent ht mprev y0 at
if isempty(ht)
    ht = 0;  mprev = -1;  y0 = y;  at = 0;
end
if mode ~= mprev
    ht = 0;  y0 = y;  at = 0;                 % 그 모드에 들어선 순간의 동 — DockLook 이 쓴다
end
mprev = mode;

x_ref = x;  y_ref = y;  psi_s = psi;  u_lim = 0;  v_lim = 0;
at_pt = 0;  hold_ok = 0;  hold_t = 0;

row = 0;
m = round(mode);
if m >= 2 && m <= 7
    row = m - 1;
elseif m == 11
    row = 7;
elseif m == 13
    row = 8;
end
if row == 0
    return
end

x_ref = STA_P(row, 1);
y_ref = STA_P(row, 2);
if isnan(y_ref)
    y_ref = bay;
end
%  DockLook — 북으로 먼저 올라간 뒤 옆으로 옮긴다. 함께 움직이면 선체가 WP1 부표(북 10 · 동 0)를
%  비스듬히 스친다 (오프라인 확인 : 여유 0.13 m → 1.77 m)
if m == 3 && x < x_ref - 3.0
    y_ref = y0;
end
psi_s = STA_P(row, 3);
u_lim = STA_P(row, 4);
v_lim = STA_P(row, 5);

d = sqrt((x_ref - x)^2 + (y_ref - y)^2);
U = sqrt(u*u + v*v);
e = psi_s - psi;   e = atan2(sin(e), cos(e));
R = R_at;   Ua = U_at;
if m == 7
    R = R_exit;   Ua = 0.35;            % 빠져나올 때는 멈출 필요가 없다 — 바로 다음 구간으로
end
if d < R && U < Ua && abs(e) < E_at
    at = at + Ts_tp;
    if m == 7 || at >= at_hold
        at_pt = 1;
    end
else
    at = 0;
end

if m == 2 || m == 11
    if m == 2
        dw = sqrt((hold_prm(1) - x)^2 + (hold_prm(2) - y)^2);
    else
        dw = sqrt((hold_prm(3) - x)^2 + (hold_prm(4) - y)^2);
    end
    if dw <= hold_prm(5) && U <= hold_prm(6)
        ht = ht + Ts_tp;
    else
        ht = 0;
    end
    if ht >= hold_prm(7)
        hold_ok = 1;
    end
    hold_t = ht;
end
end
