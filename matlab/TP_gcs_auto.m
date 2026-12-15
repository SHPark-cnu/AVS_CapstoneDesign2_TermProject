function out = TP_gcs_auto(v, t)
%TP_GCS_AUTO  해양누리공원 GCS — 위성지도 위의 항적 · 임무 상태판 · 명령 대비 실제 실시간 플롯
%
%   **모니터링 전용이다** (규정 4.2(12), 요구조건 4-G).  키보드·마우스 입력을 받지 않고,
%   모델에 값을 돌려주지 않는다. 지도를 눌러도 아무 일도 일어나지 않는다.
%
%   모델의 GCS 블록이 제어 주기마다 부른다.     TP_gcs_auto(v, t)
%   모델의 InitFcn 이 실행 전에 창을 세운다.     TP_gcs_auto('init', 모델이름)
%   그림 핸들 (캡처용)                           f = TP_gcs_auto()
%   지금까지의 기록 (채점·요약용)                S = TP_gcs_auto('result')
%
%   v 의 순서 — build_tp_auto.m 의 busTags 와 **같은 표**다
%      1 x_n   2 y_n   3 psi   4 u   5 v   6 r   7 FL   8 FR   9 FB   10 X  11 Y  12 N
%     13 x_true 14 y_true 15 valid 16 mode 17 psi_d 18 u_cmd 19 v_cmd 20 x_ref 21 y_ref
%     22 gate_p 23 sb 24 bay_sel 25 odir 26 turns 27 obs_d 28 wp_idx 29 hold_t 30 s_meas
%     31 bay_ok 32 gate_brg
%
%   화면
%     왼쪽 위    위성지도 — 코스(게이트 · WP 링 · 도크 · 탐색 부표 · 장애물 · 가상경계선), 항적, 선체, 선수 방향 (D1 · D2)
%     왼쪽 아래  임무 상태판 — 현재 모드(Stateflow 상태 이름, D3), 구간 시각, 게이트 · 위치유지 · 접촉 · 경계 집계
%     오른쪽     D4 선수각  ψ vs ψ_d  ·  D5 전진속도 u vs u_cmd  ·  D6 횡속도 v vs v_cmd  ·  D7 위치 x,y vs 기준
%                제목에 실시간 RMS 와 문턱 (요구조건 4-D-2)

persistent G

if nargin == 0
    out = [];
    if ~isempty(G) && isfield(G, 'fig') && isvalid(G.fig), out = G.fig; end
    return
end
if ischar(v) || isstring(v)
    switch char(v)
        case 'init',   G = build(char(t));   if nargout, out = G.fig; end
        case 'result', out = result(G);
    end
    return
end

v = double(v(:)).';
if nargout, out = 1; end
if isempty(G), G = build(getappdata(0, 'TP_gcs_model')); end
if v(15) < 0.5, return; end                      % 첫 메시지 전

%% 기록
G.n = G.n + 1;
if G.n > size(G.D, 1), G.D(end + 5000, 1) = 0; end
G.D(G.n, :) = [t, v];
if G.n == 1, G.w0 = tic; G.t0 = t; end
G.wall = toc(G.w0);

%% 판정 — 채점(TP_score)과 같은 규칙을 실시간으로
m  = round(v(16));
xt = v(13);   yt = v(14);                        % 참값 위치 — 접촉 · 경계 · 게이트는 참값으로 센다
if m ~= G.mprev
    G.tmode(end + 1, :) = [m, t];
    G.tchg = t;   G.mprev = m;
end
dt = t - G.tPrev;   G.tPrev = t;
U  = hypot(v(4), v(5));
%  탐색 방향 출처 — 부표로 가는 동안(모드 8) 카메라가 색을 한 번이라도 정했는가를 부표마다 붙잡아 둔다.
%  선회 중(모드 9)에는 인지 노드가 값을 내지 않으므로 지금 값(v(30))만 보면 '규정표' 로 잘못 보인다
if m == 8 && v(30) > 0.5
    G.scam(min(max(round(v(23)), 1), 3)) = true;
end
%  게이트 — 다음 게이트의 북 좌표를 북쪽으로 넘는 순간 동쪽이 두 부표 사이인가
if G.gk <= size(G.C.gate, 1) && G.xprev < G.C.gate(G.gk, 1) && xt >= G.C.gate(G.gk, 1)
    g = G.C.gate(G.gk, :);
    G.gpass(G.gk) = abs(yt - g(2)) <= g(3) - G.C.gate_r;
    G.gk = G.gk + 1;
end
G.xprev = xt;
%  위치유지 — 5 m · 0.1 m/s · 5 초  (GPS 위치로 — 배가 아는 자리)
for k = 1:2
    d = hypot(v(1) - G.C.wp(k, 1), v(2) - G.C.wp(k, 2));
    G.dist(k) = d;
    if d <= G.C.hold_R && U <= G.C.hold_U, G.hold(k) = G.hold(k) + max(dt, 0); else, G.hold(k) = 0; end
    G.inside(k) = G.inside(k) || d <= G.C.hold_R;
    if G.hold(k) >= G.C.hold_T && isnan(G.done(k)), G.done(k) = t; end
end
%  접촉 — 선체 사각형과 장애물 원 사이 (닿는 순간을 한 번으로 센다)
cl = hull_clear(G.C, xt, yt, v(3));
G.cmin = min(G.cmin, cl);
if cl < 0 && ~G.incontact
    G.ncontact = G.ncontact + 1;   G.incontact = true;
    G.contacts(end + 1, :) = [t, xt, yt];
elseif cl > 0.1
    G.incontact = false;
end
%  가상경계선 — 장애물 구간(동 -70 ~ -30) 안에서 북 -46 ~ -8 을 벗어나면 실격
if m == 12 && yt < G.C.box(4) && yt > G.C.box(3) && (xt < G.C.box(1) || xt > G.C.box(2))
    G.boxout = true;
end
%  RMS 누적 (D4 ~ D7) — 모드가 바뀐 뒤 잠깐(과도)은 뺀다
ts = t - G.tchg;
if any(m == [2 3 4 5 6 7 11 13]) && ts > 5
    e = atan2(sin(v(17) - v(3)), cos(v(17) - v(3)));   G.acc(1, :) = G.acc(1, :) + [e^2 1];
end
if any(m == [1 8 10 12]) && ts > 3
    G.acc(2, :) = G.acc(2, :) + [(v(18) - v(4))^2 1];
end
if any(m == [5 7])
    G.acc(3, :) = G.acc(3, :) + [(v(19) - v(5))^2 1];
end
if any(m == [2 11]) && G.dist(1 + (m == 11)) <= G.C.hold_R
    G.acc(4, :) = G.acc(4, :) + [(v(20) - v(1))^2 + (v(21) - v(2))^2 1];
end

%% 그리기
if ~isequal(getappdata(0, 'TP_gcs_on'), false) && t - G.tDraw >= G.every
    G.tDraw = t;
    if ~isvalid(G.fig), G = rebuild(G); end
    draw(G, v, t);
    drawnow limitrate
    rec = getappdata(0, 'TP_rec');
    if isstruct(rec) && t - G.tRec >= rec.every
        if ~isfolder(rec.dir), mkdir(rec.dir); end
        G.tRec = t;
        fr = getframe(G.fig);   im = fr.cdata;
        if size(im, 2) > 2000, im = im(1:2:end, 1:2:end, :); end
        imwrite(im, fullfile(rec.dir, sprintf('gcs_%013.0f_%07.1f.jpg', ...
                double(java.lang.System.currentTimeMillis()), t)), 'Quality', 90);
    end
end
end

% =====================================================================
function G = build(mdl)
G.mdl = mdl;
G.C = TP_course();
G.lat0  = base_or('lat0_tp', 35.1862095);
G.lon0  = base_or('lon0_tp', 128.5665903);
G.every = base_or('animate_every', 0.5);
G.win   = base_or('gcs_window', 120);
G.scale = base_or('boat_scale', 2.0);
G.view  = base_or('gcs_view', [-55 40 -85 25]);
G.bm    = base_or('basemap_name', 'satellite');
G.names = base_or('mode_names', {});
[G.dLat, G.dLon] = deg_per_m(G.lat0);
G.D = zeros(20000, 33);   G.n = 0;   G.wall = 0;   G.t0 = 0;
G.tPrev = 0;   G.tDraw = -inf;   G.tRec = -inf;   G.mprev = -1;   G.tchg = 0;
G.tmode = zeros(0, 2);
G.gk = 1;   G.gpass = false(1, 6);   G.xprev = -inf;
G.hold = [0 0];   G.done = [NaN NaN];   G.dist = [NaN NaN];   G.inside = [false false];
G.ncontact = 0;   G.incontact = false;   G.contacts = zeros(0, 3);   G.cmin = inf;   G.boxout = false;
G.acc = zeros(4, 2);
G.scam = false(1, 3);
G = rebuild(G);
end

function G = rebuild(G)
old = findall(0, 'Type', 'figure', 'Tag', 'TP_gcs');
delete(old);
scr = get(0, 'ScreenSize');
w = min(1560, scr(3) - 60);   h = min(900, scr(4) - 120);
G.fig = figure('Name', '해양누리공원 GCS — 자율 임무 모니터링 (조종 입력 없음)', 'NumberTitle', 'off', ...
               'Tag', 'TP_gcs', 'Color', 'w', 'Position', [scr(3) - w - 20, 60, w, h]);
C = G.C;
% --- 위성지도 ---------------------------------------------------------
G.gx = geoaxes(G.fig, 'Position', [0.06 0.33 0.43 0.62]);
for b = {G.bm, 'satellite', 'topographic', 'streets-light', 'none'}
    try, geobasemap(G.gx, b{1}); drawnow; G.basemap = b{1}; break; catch, end
end
hold(G.gx, 'on');
[la, lo] = ll(G, G.view(1:2), G.view(3:4));
geolimits(G.gx, la, lo);
G.gx.LatitudeLabel.String = '';   G.gx.LongitudeLabel.String = '';
%  코스
for k = 1:6
    g = C.gate(k, :);
    [a1, o1] = ll(G, g(1), g(2) + g(3));   [a2, o2] = ll(G, g(1), g(2) - g(3));
    geoplot(G.gx, a1, o1, 'o', 'MarkerSize', 5, 'MarkerFaceColor', [0.9 0.1 0.1], 'Color', 'w');
    geoplot(G.gx, a2, o2, 'o', 'MarkerSize', 5, 'MarkerFaceColor', [0.1 0.7 0.2], 'Color', 'w');
end
th = linspace(0, 2*pi, 73);
for k = 1:2
    [rla, rlo] = ll(G, C.wp(k, 1) + C.hold_R*cos(th), C.wp(k, 2) + C.hold_R*sin(th));
    G.hRing(k) = geoplot(G.gx, rla, rlo, '-', 'Color', [1.00 0.60 0.15], 'LineWidth', 1.4);
end
dock_n = [C.bay_in C.bay_in+7.6 C.bay_in+7.6 C.bay_in];
for e = [-12.9 -4.3 4.3 12.9]
    [a, o] = ll(G, [C.bay_in C.bay_back], [e e]);   geoplot(G.gx, a, o, '-', 'Color', [0.3 0.4 1], 'LineWidth', 2);
end
[a, o] = ll(G, [29.8 29.8], [-13.2 13.2]);   geoplot(G.gx, a, o, '-', 'Color', [0.3 0.4 1], 'LineWidth', 2);
G.hBay = geoplot(G.gx, NaN, NaN, 's', 'MarkerSize', 12, 'LineWidth', 2, 'Color', [1 1 0]);
cs = [0.9 0.1 0.1; 0.1 0.75 0.2; 0.95 0.85 0.1];
for k = 1:3
    [a, o] = ll(G, C.search(k, 1), C.search(k, 2));
    geoplot(G.gx, a, o, 'o', 'MarkerSize', 7, 'MarkerFaceColor', cs(k, :), 'Color', 'w');
end
[a, o] = ll(G, C.obs(C.obs(:,4) >= 2 & C.obs(:,4) <= 4, 1), C.obs(C.obs(:,4) >= 2 & C.obs(:,4) <= 4, 2));
geoplot(G.gx, a, o, '.', 'Color', [1 1 1], 'MarkerSize', 6);
bx = C.box;
[a, o] = ll(G, [bx(1) bx(2) bx(2) bx(1) bx(1)], [bx(3) bx(3) bx(4) bx(4) bx(3)]);
geoplot(G.gx, a, o, '--', 'Color', [1 0.25 0.25], 'LineWidth', 1.4);
G.hTrail = geoplot(G.gx, NaN, NaN, '-', 'Color', [1.00 0.90 0.10], 'LineWidth', 2.0);
G.hRef   = geoplot(G.gx, NaN, NaN, '+', 'Color', [0.2 1 1], 'MarkerSize', 10, 'LineWidth', 1.5);
G.hHull  = geoplot(G.gx, NaN, NaN, '-', 'Color', [0.10 0.95 1.00], 'LineWidth', 2.0);
G.hHead  = geoplot(G.gx, NaN, NaN, '-', 'Color', [1.00 0.20 0.20], 'LineWidth', 2.0);
G.hCont  = geoplot(G.gx, NaN, NaN, 'x', 'Color', [1 0 1], 'MarkerSize', 12, 'LineWidth', 2.5);
title(G.gx, '노랑 항적 · 하늘색 선체 · 빨강 선수 방향 · + 지금 기준점 · × 접촉');

% --- 오른쪽 플롯 넷 (D4 ~ D7) ---------------------------------------------
x0 = 0.57;  wd = 0.41;  ht = 0.175;   yb = [0.785 0.550 0.315 0.075];
for k = 1:4
    G.ax(k) = axes('Parent', G.fig, 'Position', [x0 yb(k) wd ht]); %#ok<LAXES>
    hold(G.ax(k), 'on');   grid(G.ax(k), 'on');   box(G.ax(k), 'on');
end
xlabel(G.ax(4), '시간 [s]');
G.hPsi  = plot(G.ax(1), NaN, NaN, '-', 'Color', [0.86 0.08 0.08], 'LineWidth', 1.4);
G.hPsiD = plot(G.ax(1), NaN, NaN, '--', 'Color', [0.1 0.1 0.1], 'LineWidth', 1.1);
legend(G.ax(1), {'\psi 실제', '\psi_d 명령'}, 'Location', 'northwest', 'FontSize', 8);
set(G.ax(1), 'YLim', [-200 200], 'YTick', -180:90:180);
G.hU  = plot(G.ax(2), NaN, NaN, '-', 'Color', [0.86 0.08 0.08], 'LineWidth', 1.4);
G.hUc = plot(G.ax(2), NaN, NaN, '--', 'Color', [0.1 0.1 0.1], 'LineWidth', 1.1);
legend(G.ax(2), {'u 실제', 'u_{cmd}'}, 'Location', 'northwest', 'FontSize', 8);
G.hV  = plot(G.ax(3), NaN, NaN, '-', 'Color', [0.05 0.45 0.85], 'LineWidth', 1.4);
G.hVc = plot(G.ax(3), NaN, NaN, '--', 'Color', [0.1 0.1 0.1], 'LineWidth', 1.1);
legend(G.ax(3), {'v 실제', 'v_{cmd}'}, 'Location', 'northwest', 'FontSize', 8);
G.hX  = plot(G.ax(4), NaN, NaN, '-', 'Color', [0.11 0.31 0.85], 'LineWidth', 1.4);
G.hXr = plot(G.ax(4), NaN, NaN, '--', 'Color', [0.11 0.31 0.85], 'LineWidth', 1.0);
G.hY  = plot(G.ax(4), NaN, NaN, '-', 'Color', [0.05 0.58 0.53], 'LineWidth', 1.4);
G.hYr = plot(G.ax(4), NaN, NaN, '--', 'Color', [0.05 0.58 0.53], 'LineWidth', 1.0);
legend(G.ax(4), {'x 북', 'x_{ref}', 'y 동', 'y_{ref}'}, 'Location', 'northwest', 'FontSize', 8, 'NumColumns', 2);

% --- 임무 상태판 (D3) ----------------------------------------------------
axT = axes('Parent', G.fig, 'Position', [0.01 0.01 0.53 0.29], 'XLim', [0 1], 'YLim', [0 1], ...
           'XTick', [], 'YTick', [], 'Box', 'on', 'Color', [0.97 0.98 1.00]);
G.txtMode = text(axT, 0.02, 0.92, '모드 : 대기', 'FontSize', 15, 'FontWeight', 'bold', 'Color', [0.35 0.1 0.6], ...
                 'Interpreter', 'none', 'VerticalAlignment', 'top');
G.txtL = text(axT, 0.02, 0.74, '', 'FontName', 'Malgun Gothic', 'FontSize', 9.5, 'Interpreter', 'none', ...
              'VerticalAlignment', 'top');
G.txtR = text(axT, 0.52, 0.74, '', 'FontName', 'Malgun Gothic', 'FontSize', 9.5, 'Interpreter', 'none', ...
              'VerticalAlignment', 'top');
set(G.txtL, 'String', {'Simulink 에서 Run 을 누르면 값이 들어온다.', '', ...
    '이 창은 모니터링 전용이다 — 입력을 받지 않는다 (규정 4.2(12))'});
drawnow
end

% =====================================================================
function draw(G, v, t)
D  = G.D(1:G.n, :);   tv = D(:, 1);
[la, lo] = ll(G, D(:, 2), D(:, 3));
set(G.hTrail, 'LatitudeData', la, 'LongitudeData', lo);
L = 2.45*G.scale;   Bh = 1.23*G.scale;
bx = L*[-1 -1 0.45 1 0.45 -1];   by = Bh*[1 -1 -1 0 1 1];
c = cos(v(3));   s = sin(v(3));
[hla, hlo] = ll(G, v(1) + bx*c - by*s, v(2) + bx*s + by*c);
set(G.hHull, 'LatitudeData', hla, 'LongitudeData', hlo);
[dla, dlo] = ll(G, v(1) + [0 2.4*L]*c, v(2) + [0 2.4*L]*s);
set(G.hHead, 'LatitudeData', dla, 'LongitudeData', dlo);
if v(22) > 0.5
    [a, o] = ll(G, v(20), v(21));   set(G.hRef, 'LatitudeData', a, 'LongitudeData', o);
else
    set(G.hRef, 'LatitudeData', NaN, 'LongitudeData', NaN);
end
m = round(v(16));
if m >= 4
    [a, o] = ll(G, 26, v(24));   set(G.hBay, 'LatitudeData', a, 'LongitudeData', o);
end
if ~isempty(G.contacts)
    [a, o] = ll(G, G.contacts(:, 2), G.contacts(:, 3));   set(G.hCont, 'LatitudeData', a, 'LongitudeData', o);
end
for k = 1:2
    if ~isnan(G.done(k)),          set(G.hRing(k), 'Color', [0.20 0.90 0.30], 'LineWidth', 2.4);
    elseif G.dist(k) <= G.C.hold_R, set(G.hRing(k), 'Color', [1.00 1.00 0.20], 'LineWidth', 2.4);
    else,                           set(G.hRing(k), 'Color', [1.00 0.60 0.15], 'LineWidth', 1.4);
    end
end

%  플롯 — 최근 gcs_window 초
i0 = find(tv >= t - G.win, 1);   if isempty(i0), i0 = 1; end
T = tv(i0:end);   E = D(i0:end, :);
p  = wrapdeg(E(:, 4));   pd = wrapdeg(E(:, 18));
p([false; abs(diff(p)) > 180]) = NaN;   pd([false; abs(diff(pd)) > 180]) = NaN;
set(G.hPsi, 'XData', T, 'YData', p);       set(G.hPsiD, 'XData', T, 'YData', pd);
set(G.hU,   'XData', T, 'YData', E(:, 5)); set(G.hUc,  'XData', T, 'YData', E(:, 19));
set(G.hV,   'XData', T, 'YData', E(:, 6)); set(G.hVc,  'XData', T, 'YData', E(:, 20));
xr = E(:, 21);   yr = E(:, 22);   xr(E(:, 23) < 0.5) = NaN;   yr(E(:, 23) < 0.5) = NaN;
set(G.hX, 'XData', T, 'YData', E(:, 2));   set(G.hXr, 'XData', T, 'YData', xr);
set(G.hY, 'XData', T, 'YData', E(:, 3));   set(G.hYr, 'XData', T, 'YData', yr);
te = 20*ceil(max(t, 1)/20);   xl = [max(0, te - G.win), te];
if ~isequal(get(G.ax(1), 'XLim'), xl), set(G.ax, 'XLim', xl); end
pad_y(G.ax(2), E(:, [5 19]), 0.5);
pad_y(G.ax(3), E(:, [6 20]), 0.25);
pad_y(G.ax(4), E(:, 2:3), 20);
r = rms4(G);
ttl = {sprintf('D4 선수각 [deg]   정상상태 RMS %s  (문턱 5°)', fmt(r(1)*180/pi, '°')), ...
       sprintf('D5 전진속도 u [m/s]   RMS %s  (문턱 0.2)', fmt(r(2), ' m/s')), ...
       sprintf('D6 횡속도 v [m/s]   옆걸음 RMS %s  (문턱 0.15)', fmt(r(3), ' m/s')), ...
       sprintf('D7 위치 [m]  (북 x · 동 y)   위치유지 RMS %s  (문턱 1.0)', fmt(r(4), ' m'))};
for k = 1:4, title(G.ax(k), ttl{k}, 'FontSize', 9.5); end

%  상태판
nm = sprintf('%d', m);
if m + 1 <= numel(G.names), nm = G.names{m + 1}; end
sb = round(v(23));   col = {'빨강', '초록', '노랑'};
extra = '';
if m == 8
    %  선회 방향(odir)은 선회에 들어갈 때 정해진다 — 가는 동안에는 앞 부표의 값이 남아 있으므로 쓰지 않는다
    extra = sprintf('   — %s 부표로 이동, %s', col{min(max(sb,1),3)}, ...
                    tern(G.scam(min(max(sb,1),3)), '카메라가 색을 읽음', '색 판정 중'));
elseif m == 9
    dr = '우현선회(시계)';   if v(25) < 0, dr = '좌현선회(반시계)'; end
    extra = sprintf('   — %s 부표, %s, %.2f 바퀴', col{min(max(sb,1),3)}, dr, v(26));
elseif m >= 4 && m <= 7
    extra = sprintf('   — 베이 동 %+.1f m', v(24));
end
set(G.txtMode, 'String', sprintf('모드 %d : %s%s', m, nm, extra));
[lat, lon] = ll(G, v(1), v(2));
el = t - G.t0;
seg = {};
for k = 2:size(G.tmode, 1)
    mk = G.tmode(k, 1);   n2 = sprintf('%d', mk);
    if mk + 1 <= numel(G.names), n2 = G.names{mk + 1}; end
    seg{end + 1} = sprintf('%6.1f s  %s', G.tmode(k, 2) - G.t0, n2); %#ok<AGROW>
end
if numel(seg) > 9, seg = seg(end-8:end); end
hs = cell(1, 2);
for k = 1:2
    if ~isnan(G.done(k)),           hs{k} = sprintf('WP%d 성공 (t = %.1f s)', k, G.done(k) - G.t0);
    elseif G.dist(k) <= G.C.hold_R,  hs{k} = sprintf('WP%d 링 안 %.2f m — 정지 %.1f / 5 s', k, G.dist(k), G.hold(k));
    else,                            hs{k} = sprintf('WP%d 거리 %.1f m', k, G.dist(k));
    end
end
set(G.txtL, 'String', [{sprintf('경과 %.1f s  (제한 900 s)    벽시계 %.0f s', el, G.wall), ...
    sprintf('위도 %.7f°  경도 %.7f°', lat, lon), ...
    sprintf('북 %+7.2f  동 %+7.2f m   ψ %+6.1f°  ψ_d %+6.1f°', v(1), v(2), v(3)*180/pi, wrapdeg(v(17))), ...
    sprintf('u %+5.2f (명령 %+5.2f)  v %+5.2f (명령 %+5.2f) m/s', v(4), v(18), v(5), v(19)), ...
    sprintf('추력 좌 %+4.0f 우 %+4.0f 선수 %+4.0f N', v(7), v(8), v(9)), ...
    '— 구간 시각 —'}, seg]);
set(G.txtR, 'String', { ...
    sprintf('게이트 통과 %d / 6   (지난 것 %d)', sum(G.gpass), G.gk - 1), ...
    hs{1}, hs{2}, ...
    sprintf('접촉 %d 회   선체 최소 여유 %.2f m', G.ncontact, G.cmin), ...
    sprintf('라이다 앞쪽 최근접 %.1f m', v(27)), ...
    sprintf('가상경계선 %s', tern(G.boxout, '** 이탈 — 실격 **', '안')), ...
    srcline(G, m, sb), ...
    sprintf('도크 표식 인지 : %s', tern(v(31) > 0.5, '잡힘', '—')), ...
    sprintf('임무점수(잠정) %.1f s = %.1f + 접촉 %d × 30', el + 30*G.ncontact, el, G.ncontact)});
end

% =====================================================================
function S = result(G)
S = struct('n', 0);
if isempty(G) || ~isfield(G, 'n') || G.n == 0, return; end
D = G.D(1:G.n, :);
S.n = G.n;   S.D = D;   S.t = D(:, 1);
nm = {'x_n','y_n','psi','u','v','r','FL','FR','FB','X','Y','N','x_true','y_true','valid','mode','psi_d', ...
      'u_cmd','v_cmd','x_ref','y_ref','gate_p','sb','bay_sel','odir','turns','obs_d','wp_idx','hold_t', ...
      's_meas','bay_ok','gate_brg'};
for k = 1:numel(nm), S.(nm{k}) = D(:, k + 1); end
S.path = sum(hypot(diff(S.x_true), diff(S.y_true)));
S.wall = G.wall;   S.pace = (S.t(end) - S.t(1))/max(S.wall, eps);
S.gps_err = hypot(S.x_n - S.x_true, S.y_n - S.y_true);
S.hold_done = G.done - G.t0;   S.inside = G.inside;   S.dist_end = G.dist;
S.gpass = G.gpass;   S.ncontact = G.ncontact;   S.contacts = G.contacts;   S.cmin = G.cmin;
S.boxout = G.boxout;   S.tmode = G.tmode;   S.rms = rms4(G);   S.names = G.names;
if isfield(G, 'basemap'), S.basemap = G.basemap; end
end

% =====================================================================
function cl = hull_clear(C, x, y, psi)
%HULL_CLEAR  선체 사각형(4.9 × 2.46 m)과 가장 가까운 장애물 원 사이 [m]. 음수면 닿았다
O  = C.obs;
dx = O(:, 1) - x;   dy = O(:, 2) - y;
near = abs(dx) < 12 & abs(dy) < 12;
if ~any(near), cl = 99; return; end
dx = dx(near);   dy = dy(near);   r = O(near, 3);
c = cos(psi);   s = sin(psi);
ex =  c*dx + s*dy;   ey = -s*dx + c*dy;
qx = max(abs(ex) - C.boat_L/2, 0);   qy = max(abs(ey) - C.boat_B/2, 0);
cl = min(hypot(qx, qy) - r);
end

function r = rms4(G)
r = sqrt(G.acc(:, 1)./max(G.acc(:, 2), 1));
r(G.acc(:, 2) == 0) = NaN;
end

function s = fmt(x, u)
if isnan(x), s = '—'; else, s = sprintf('%.3g%s', x, u); end
end

function s = srcline(G, m, sb)
%  탐색 방향 출처 — 부표마다 카메라로 정했는가 (모드 8 에서 붙잡은 값)
k = min(max(sb, 1), 3);
if m == 8 || m == 9
    s = sprintf('탐색 방향 출처 : %s', tern(G.scam(k), '카메라 인지', '규정표 (인지 없음)'));
elseif m < 8
    s = '탐색 방향 출처 : —';
else
    s = sprintf('탐색 방향 출처 : 카메라 인지 %d / 3', sum(G.scam));
end
end

function s = tern(c, a, b)
if c, s = a; else, s = b; end
end

function d = wrapdeg(a)
d = atan2(sin(a), cos(a))*180/pi;
end

function [lat, lon] = ll(G, x_n, y_n)
lat = G.lat0 + x_n*G.dLat;
lon = G.lon0 + y_n*G.dLon;
end

function [dLat, dLon] = deg_per_m(lat0)
a  = 6378137.0;   f = 1/298.257223563;   e2 = f*(2 - f);
W  = 1 - e2*sind(lat0)^2;
M  = a*(1 - e2)/W^1.5;   N = a/sqrt(W);
dLat = rad2deg(1/M);   dLon = rad2deg(1/(N*cosd(lat0)));
end

function val = base_or(nm, def)
val = def;
try
    if evalin('base', sprintf('exist(''%s'',''var'')', nm)) == 1, val = evalin('base', nm); end
catch
end
end

function pad_y(ax, D, step)
lo = min(D(:));   hi = max(D(:));
if ~isfinite(lo) || ~isfinite(hi), return; end
yl = [step*floor((lo - 0.05*step)/step), step*ceil((hi + 0.05*step)/step)];
if yl(2) <= yl(1), yl(2) = yl(1) + step; end
if ~isequal(get(ax, 'YLim'), yl), set(ax, 'YLim', yl); end
end
