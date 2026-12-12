function [bay_in, bay_ok, s_dir, s_meas, obs_d, gate_brg] = PercepSim(mode, sb, x, y, psi, OBS_C, dock_truth_e, search_def, obs_fov)
%#codegen
% 오프라인 모델의 **가짜 인지** — 가제보가 없으니 인지 노드가 낼 값을 정답으로 대신 낸다
%   (출력 꼴은 VRX 모델의 PercepFresh 와 같다. 그래서 Mission 부터 뒤는 두 모델이 같다)
%
%   bay       DockLook(3) 에서 정답 베이 (TP_auto_setup 의 dock_target)
%   s_dir     규정표 그대로
%   obs_d     가상 라이다 — 라이다 자리(선수 쪽 0.7 m)에서 앞쪽 ±obs_fov 안의 장애물 겉면까지 가장 가까운 거리
%             OBS_C = [북 동 반지름]  (TP_course 의 원 목록)

bay_in = dock_truth_e;
bay_ok = 0;
if round(mode) == 3
    bay_ok = 1;
end
k = min(max(round(sb), 1), 3);
s_dir  = search_def(k);
s_meas = 0;
gate_brg = 0;

lx = x + 0.7*cos(psi);   ly = y + 0.7*sin(psi);
obs_d = 99;
for i = 1:size(OBS_C, 1)
    dx = OBS_C(i, 1) - lx;   dy = OBS_C(i, 2) - ly;
    r  = sqrt(dx*dx + dy*dy);
    if r < 40
        b = atan2(dy, dx) - psi;   b = atan2(sin(b), cos(b));
        if abs(b) < obs_fov*pi/180
            obs_d = min(obs_d, max(r - OBS_C(i, 3), 0.05));
        end
    end
end
end
