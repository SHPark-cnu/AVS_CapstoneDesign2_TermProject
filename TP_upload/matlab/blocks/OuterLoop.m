function [u_cmd, v_cmd] = OuterLoop(x_ref, y_ref, x, y, psi, gate_p, u_ff, u_lim, v_lim, Kp_x, Kp_y)
%#codegen
% 바깥 고리 — 위치 오차 → 선체고정 오차 → P → 속도 포화  (6주차 OuterLoop 와 같은 구조·이득)
%
%   gate_p = 1  정지점 모드 : 속도 지령을 위치 오차에서 만든다 (3 자유도 위치유지 · 옆걸음)
%   gate_p = 0  경로·궤도 모드 : 전진 속도는 유도가 준 u_ff, 횡 속도 지령은 0
%   (두 가지는 동시에 켜지지 않는다 — RefSelect 가 보장)

eN = x_ref - x;
eE = y_ref - y;
ex =  cos(psi)*eN + sin(psi)*eE;            % 앞쪽 오차 [m]
ey = -sin(psi)*eN + cos(psi)*eE;            % 우현쪽 오차 [m]

if gate_p > 0.5
    u_cmd = min(max(Kp_x*ex, -u_lim), u_lim);
    v_cmd = min(max(Kp_y*ey, -v_lim), v_lim);
else
    u_cmd = u_ff;
    v_cmd = 0;
end
end
