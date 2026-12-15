function [psi_lo, u_lo, turns, exit_ok, r_o] = OrbitVF(mode, sb, odir, x, y, ORB_C, ORB_NEXT, orbit_r, orbit_pc, orbit_exit, orbit_turns, orbit_u)
%#codegen
% 부표 중심 선회 — 벡터필드 로이터링 (7주차 LoiterVF) + 바퀴 수 (8주차 TurnCount)
%
%   쓰는 모드 : 9 SearchOrbit.  중심은 ORB_C(sb,:) [북 동]
%   방향 odir : +1 시계(우현선회 — 빨강·초록),  -1 반시계(좌현선회 — 노랑)   규정 5.2(6)
%               Stateflow 가 인지 결과로 정해 넘긴다
%
%   벡터필드 (Jung 외, 식 30)   chi = theta + atan2(orbit_pc*r, -(r - orbit_r)),  orbit_pc 의 부호 = 방향
%
%   바퀴 수 — 궤도에 올라선 뒤(|r - orbit_r| < 0.35 orbit_r)부터 중심각 변화를 쌓는다.
%     turns > 0 은 **정한 방향으로** 돈 바퀴 수다 (반대로 돌면 음수)
%   빠져나가도 되는가 exit_ok
%     요구 바퀴를 채웠고,  다음 목적지 ORB_NEXT(sb,:) 가 "지금 나아가는 쪽(접선)" 과
%     "부표에서 멀어지는 쪽(바깥 반지름)" 사이에 들 때 (접선 기준 바깥으로 -100° ~ 안으로 +20°)
%     — 이때 빠지면 배는 부표를 등지고 나간다. 반대쪽에서 빠지면 다음 길이 부표를 가로지른다

persistent acc thp armed mprev sprev
if isempty(acc)
    acc = 0;  thp = 0;  armed = 0;  mprev = -1;  sprev = -1;
end

psi_lo = 0;  u_lo = 0;  turns = 0;  exit_ok = 0;  r_o = 0;
if mode < 8.5 || mode > 9.5
    mprev = mode;  acc = 0;  armed = 0;
    return
end
if mprev < 8.5 || mprev > 9.5 || sb ~= sprev
    acc = 0;  armed = 0;
end
mprev = mode;  sprev = sb;

s  = min(max(round(sb), 1), 3);
xc = ORB_C(s, 1);   yc = ORB_C(s, 2);
dx = x - xc;     dy = y - yc;
r  = sqrt(dx*dx + dy*dy);
if r < 1e-6, r = 1e-6; end
theta = atan2(dy, dx);                          % 중심에서 본 배의 방위 (북 0, 시계 +)

dirn = 1;
if odir < 0, dirn = -1; end
chi    = theta + atan2(dirn*orbit_pc*r, -(r - orbit_r));
psi_lo = atan2(sin(chi), cos(chi));
u_lo   = orbit_u;
r_o    = r;

if armed < 0.5
    if abs(r - orbit_r) <= 0.35*orbit_r
        armed = 1;  thp = theta;
    end
else
    d = theta - thp;   d = atan2(sin(d), cos(d));
    acc = acc + d;     thp = theta;
end
turns = dirn*acc/(2*pi);

thn = atan2(ORB_NEXT(s, 2) - yc, ORB_NEXT(s, 1) - xc);       % 다음 목적지의 방위 (중심에서)
tng = theta + dirn*pi/2;                          % 지금 나아가는 방위 (접선)
dl  = thn - tng;   dl = dirn*atan2(sin(dl), cos(dl));
if turns >= orbit_turns && dl >= orbit_exit(1) && dl <= orbit_exit(2)
    exit_ok = 1;
end
end
