function [psi_los, u_los, done, idx, d_end] = PathLOS(mode, sb, x, y, psi, obs_d, s_dir, ...
                                                     PATH_X, PATH_Y, PATH_N, PATH_U, PATH_D, PATH_R, R_sw, gov_prm, ...
                                                     orbit_r, corner_prm)
%#codegen
% 경로 추종 유도 — LOS (5주차) + 경로 관리 (8주차 WpManager 를 경로 여러 개로 늘린 것)
%
%   쓰는 모드 : 1 GateFollow (경로 1) · 8 SearchGo (경로 1+sb) · 10 WP2Go (경로 5) · 12 ObstacleRun (경로 6)
%   그 밖의 모드에서는 계산만 멈추고 0 을 낸다 (RefSelect 가 쓰지 않는다)
%
%   경로 하나 = PATH_X(p,1:PATH_N(p)), PATH_Y(p,1:PATH_N(p))  [북, 동]
%   그 모드에 들어선 순간의 배 자리를 경로의 0 번 점으로 둔다 — 어디서 들어오든 첫 다리가 생긴다
%
%   다음 점으로 넘어가는 조건 (지나가는 점)
%     그 점까지 R_sw 안에 들었거나,  진행거리(along-track)로 그 점을 넘었을 때
%     — 거리만 보면 옆으로 비껴 지나간 점을 영영 못 넘어 배가 되돌아온다
%   경로가 끝나는 조건 (마지막 점)
%     마지막 점까지 PATH_R(p) 안.  한 번 끝나면 모드가 바뀔 때까지 done = 1 을 붙잡는다
%
%   탐색 경로(2~4)의 마지막 다리 — 부표 **중심이 아니라 접선점**을 향한다
%     지금 자리에서 반경 orbit_r 원에 그은 접선의 접점 (선회 방향 s_dir 쪽).  그래서 배가 궤도에
%     접선으로 올라탄다. 중심을 겨누면 궤도 앞에서 반대쪽으로 꺾었다 도는 S 자가 생겨
%     밖에서 보면 반대로 도는 것처럼 보이고, 부표에도 붙는다 (2026-12-05 가제보 : 빨강 부표 여유 0.73 m)
%     끝 판정 — 부표 중심에서 orbit_r + PATH_R(p) 안
%
%   속도
%     PATH_U(p) 를 기본으로, 선수각 오차가 크면 줄이고 (돌 동안 앞으로 내닫지 않게),
%     정지점으로 이어지는 경로(1 · 5 · 6)는 끝에 다가갈수록 줄이고,
%     장애물 경로(6)는 라이다 최근접 거리 obs_d 로 줄이고,  gov_prm = [slow stop scale]
%     꺾이는 점 앞 corner_prm(2) m 안에서 꺾임각이 corner_prm(3) 보다 크면 corner_prm(1) 로 줄인다
%     — 벽 끝을 돌고 나서 바깥으로 밀려 선미가 벽 쪽으로 돌던 것을 막는다 (2026-12-05 가제보 : 벽 여유 0.82 m)

persistent k xs ys mprev sprev dn
if isempty(k)
    k = 1;  xs = x;  ys = y;  mprev = -1;  sprev = -1;  dn = 0;
end

psi_los = psi;  u_los = 0;  done = 0;  idx = 0;  d_end = 0;

p = 0;
if mode > 0.5 && mode < 1.5
    p = 1;
elseif mode > 7.5 && mode < 8.5
    p = 1 + min(max(round(sb), 1), 3);
elseif mode > 9.5 && mode < 10.5
    p = 5;
elseif mode > 11.5 && mode < 12.5
    p = 6;
end
if p == 0
    mprev = mode;
    return
end

%  새 경로 — 지금 자리를 0 번 점으로
if mode ~= mprev || sb ~= sprev
    k = 1;  xs = x;  ys = y;  dn = 0;
end
mprev = mode;  sprev = sb;

n = PATH_N(p);
%  지나가는 점 넘기기 — 한 스텝에 여러 점을 넘을 수도 있다
for it = 1:5
    if k >= n
        break
    end
    xe = PATH_X(p, k);  ye = PATH_Y(p, k);
    Lx = xe - xs;   Ly = ye - ys;   L = sqrt(Lx*Lx + Ly*Ly);
    s  = 0;
    if L > 1e-6
        s = ((x - xs)*Lx + (y - ys)*Ly)/L;          % 진행거리
    end
    if sqrt((xe - x)^2 + (ye - y)^2) < R_sw || s >= L
        xs = xe;  ys = ye;  k = k + 1;
    else
        break
    end
end

xe = PATH_X(p, k);  ye = PATH_Y(p, k);
d_end = sqrt((PATH_X(p, n) - x)^2 + (PATH_Y(p, n) - y)^2);
if p >= 2 && p <= 4 && k >= n
    %  탐색 — 접선점을 겨눈다 (위 설명)
    xc = PATH_X(p, n);   yc = PATH_Y(p, n);
    dd = max(d_end, orbit_r + 0.01);
    be = atan2(y - yc, x - xc);
    dr = 1;
    if s_dir < 0, dr = -1; end
    th = be + dr*acos(min(orbit_r/dd, 1));
    tx = xc + orbit_r*cos(th);   ty = yc + orbit_r*sin(th);
    if d_end < orbit_r + PATH_R(p)
        dn = 1;
    end
    done = dn;   idx = k;
    psi_los = atan2(ty - y, tx - x);
    e = psi_los - psi;   e = atan2(sin(e), cos(e));
    u_los = PATH_U(p)*max(0.25, cos(min(abs(e), pi/2)));
    return
end
if k >= n && d_end < PATH_R(p)
    dn = 1;
end
%  정지점으로 이어지는 경로는 마지막 점을 진행거리로 넘어도 끝 — 옆으로 비껴 지나가면 영영 안 끝난다
if k >= n && (p == 1 || p == 5 || p == 6)
    Lx = xe - xs;   Ly = ye - ys;   L = sqrt(Lx*Lx + Ly*Ly);
    if L > 1e-6 && ((x - xs)*Lx + (y - ys)*Ly)/L >= L
        dn = 1;
    end
end
done = dn;
idx  = k;

%  LOS — 다리 (xs,ys) → (xe,ye)
pip = atan2(ye - ys, xe - xs);
if (xe - xs)^2 + (ye - ys)^2 < 1e-6
    pip = atan2(ye - y, xe - x);
end
y_e = -(x - xs)*sin(pip) + (y - ys)*cos(pip);      % 경로 옆 오차 (우현 +)
psi_los = pip - atan(y_e/PATH_D(p));
psi_los = atan2(sin(psi_los), cos(psi_los));

%  속도
u = PATH_U(p);
e = psi_los - psi;   e = atan2(sin(e), cos(e));
u = u*max(0.25, cos(min(abs(e), pi/2)));           % 크게 돌아야 하면 천천히
if p == 1 || p == 5 || p == 6
    u = min(u, 0.35 + 0.25*d_end);                 % 정지점 앞에서 천천히
end
if p == 6 && k < n
    %  꺾이는 점 앞에서 천천히
    xn = PATH_X(p, k + 1);   yn = PATH_Y(p, k + 1);
    a1 = atan2(ye - ys, xe - xs);   a2 = atan2(yn - ye, xn - xe);
    ta = abs(atan2(sin(a2 - a1), cos(a2 - a1)));
    if ta > corner_prm(3) && sqrt((xe - x)^2 + (ye - y)^2) < corner_prm(2)
        u = min(u, corner_prm(1));
    end
end
if p == 6 && obs_d > 0
    a = (obs_d - gov_prm(2))/(gov_prm(1) - gov_prm(2));
    a = min(max(a, 0), 1);
    u = u*(gov_prm(3) + (1 - gov_prm(3))*a);               % 장애물이 가까우면 천천히
end
u_los = u;
end
