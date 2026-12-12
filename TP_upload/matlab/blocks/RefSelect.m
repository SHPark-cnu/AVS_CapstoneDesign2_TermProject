function [psi_d, u_ff, x_ref, y_ref, gate_p, u_lim, v_lim, en] = RefSelect( ...
         mode, x, y, psi, psi_los, u_los, psi_lo, u_lo, xs, ys, psi_s, uls, vls)
%#codegen
% 모드에 맞는 기준값을 고른다 — 판단은 Stateflow 가 이미 끝냈다 (8주차 ModeSwitch 와 같은 자리)
%
%   경로 모드 1 · 8 · 10 · 12   LOS 선수각 + 경로 속도        gate_p = 0 (위치 고리 끔)
%   궤도 모드 9                 벡터필드 선수각 + 궤도 속도   gate_p = 0
%   정지 모드 2~7 · 11 · 13     정지점 위치·선수각            gate_p = 1 (위치 고리 켬 → 3 자유도 위치유지)
%   0 Init                      추력 0  (en = 0)
%
%   gate_p 는 위치 고리와 횡 속도 고리를 함께 여닫는다. 경로·궤도에서는 횡 고리가 꺼져
%   선수추진기가 쉬고, 크랩각(7주차)이 그대로 남는다.

m = round(mode);
psi_d = psi;  u_ff = 0;  x_ref = x;  y_ref = y;  gate_p = 0;  u_lim = 0;  v_lim = 0;  en = 1;

if m == 1 || m == 8 || m == 10 || m == 12
    psi_d = psi_los;   u_ff = u_los;
elseif m == 9
    psi_d = psi_lo;    u_ff = u_lo;
elseif (m >= 2 && m <= 7) || m == 11 || m == 13
    psi_d = psi_s;     x_ref = xs;   y_ref = ys;   gate_p = 1;
    u_lim = uls;       v_lim = vls;
else
    en = 0;
end
end
