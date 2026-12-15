function [bay_in, bay_ok, s_dir, s_meas, obs_d, gate_brg] = PercepFresh(t, nb, vb, ns, vs, no, vo, ng, vg, sb, search_def)
%#codegen
% ROS 2 인지 노드(tp_perception_node.py · tp_obstacle_node.py)의 값을 받아 **오래된 값은 버린다**
%   (9주차 AvoidSeam 의 "명령의 나이" 와 같은 생각 — 노드가 죽으면 마지막 값이 남아 있기 때문)
%
%   /tp/dock_bay     지정 표식이 있는 베이의 동 [m] (-8.6 · 0 · 8.6).  NaN = 아직 못 고름
%   /tp/search_dir   지금 앞에 보이는 탐색 부표의 선회 방향 (+1 우현 · -1 좌현).  0 = 모름
%   /tp/obs_min      라이다 앞쪽 최근접 거리 [m].  99 = 아무것도 없음
%   /tp/gate_brg     게이트 통과 방위 (선수 기준, 우현 +) [deg].  NaN = 한 쌍이 아님 (기록용)
%
%   s_dir — 인지가 1 초 안에 방향을 냈으면 그 값, 아니면 규정표 search_def(sb) (빨강·초록 +1, 노랑 -1)
%           s_meas = 1 이면 인지 값을 쓴 것이다 (로그에 남는다)
%   이 블록은 **판단하지 않는다** — 값이 쓸 만한지만 가린다. 고르는 일은 Stateflow 가 한다

persistent tl val
if isempty(tl)
    tl  = -1e9*ones(4, 1);
    val = [NaN; 0; 99; NaN];
end
if nb, tl(1) = t; val(1) = vb; end
if ns, tl(2) = t; val(2) = vs; end
if no, tl(3) = t; val(3) = vo; end
if ng, tl(4) = t; val(4) = vg; end

bay_in = 0;  bay_ok = 0;
if t - tl(1) < 1.0 && isfinite(val(1)) && abs(val(1)) < 20
    bay_in = val(1);  bay_ok = 1;
end

k = min(max(round(sb), 1), 3);
s_dir = search_def(k);  s_meas = 0;
if t - tl(2) < 1.0 && abs(val(2)) > 0.5
    s_dir = sign(val(2));  s_meas = 1;
end

obs_d = 99;
if t - tl(3) < 0.5 && isfinite(val(3)) && val(3) > 0
    obs_d = val(3);
end

gate_brg = 0;
if t - tl(4) < 1.0 && isfinite(val(4))
    gate_brg = val(4);
end
end
