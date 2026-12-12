function build_tp_auto()
% BUILD_TP_AUTO  자율 임무 모델 둘을 만든다 — 모델이 깨지면 이 한 줄로 되돌린다
%
%     TP_auto_offline.slx   임무 → 유도 → 제어 → 추력 배분 → 운동방정식         가제보 필요 없음
%     TP_auto_vrx.slx       임무 → 유도 → 제어 → 추력 배분 → 가제보(해양누리)   위치는 GPS, 인지는 ROS 2
%
%   둘은 최상위에서 두 자리만 다르다 (쌍둥이 — 수동 조종 실습 TP_manual 과 같은 방식)
%     offline : Perception = PercepSim (정답을 대신 냄),   Plant = MotionModel
%     vrx     : Perception = ROS 2 구독 (/tp/*),           Plant = Thrusters …가제보… Navigation
%
%   최상위 사슬 (왼쪽 → 오른쪽)
%     Mission    Stateflow 차트 하나가 전 구간을 돌린다 (C1).  모드 0 ~ 13
%     Guidance   경로 LOS · 궤도 벡터필드 · 정지점 — 모드에 맞는 기준값을 고른다
%     Control    바깥 고리(위치 P) + 안쪽 고리(속도 PI 둘 + 선수각 P–D)  →  요구 힘 X · Y · N
%     Allocation 추진기 셋으로 나눈다 (6주차 배분식)  →  FL · FR · FB
%     Thrusters  /wamv/thrusters/{left,right,bow}/thrust (C3)
%   되먹임은 태그(Goto/From)로 — Navigation · Perception · 유도 판정 깃발
%
%   **제어명령은 전부 이 모델 안에서 만든다** (C2, 규정 4.2(12)).
%   ROS 2 파이썬 노드는 인지 값(베이 · 선회 방향 · 최근접 거리)만 낸다.
%
%   MATLAB Function 블록의 코드는 blocks/*.m 에 있다. 고칠 때는 그 파일을 고치고 이 빌더를 다시 돌린다.
%   함수 인자 가운데 이름이 설정 변수(TP_auto_setup)와 같은 것은 **Parameter** 로 둔다 — 선을 긋지 않는다.

    here = fileparts(mfilename('fullpath'));
    addpath(here);
    cd(here);
    evalin('base', 'TP_auto_setup');
    load_system('ros2lib');
    load_system('sflib');

    models = {'TP_auto_offline', 'TP_auto_vrx'};
    for k = 1:2
        m = models{k};
        build_one(m, k == 2, here);
        close_system(m, 0);
    end
    fprintf('\n완료. 생성된 모델:\n');
    for k = 1:2, fprintf('  %s.slx\n', fullfile(here, [models{k} '.slx'])); end
end

% =====================================================================
function build_one(m, is_vrx, here)
    try, close_system(m, 0); catch, end
    if exist(fullfile(here, [m '.slx']), 'file'), delete(fullfile(here, [m '.slx'])); end
    new_system(m);
    if is_vrx
        set_param(m, 'SolverType','Fixed-step', 'SolverName','FixedStepDiscrete');
    else
        set_param(m, 'SolverType','Fixed-step', 'SolverName','ode4');
    end
    set_param(m, 'FixedStep','Ts_tp', 'StopTime','T_end_tp', 'SimulationMode','normal', ...
                 'EnablePacing', onoff(is_vrx), 'PacingRate','1', ...
                 'ReturnWorkspaceOutputs','on', 'ReturnWorkspaceOutputsName','out');
    set_param(m, 'PostLoadFcn', sprintf('addpath(fileparts(get_param(''%s'',''FileName'')));', m), ...
                 'InitFcn',     sprintf('TP_auto_init(''%s'');', m), ...
                 'StopFcn',     sprintf('TP_auto_stop(''%s'');', m));

    W = 200;  H = 180;
    col = @(i) 60 + (i-1)*260;
    addMission(m,    [col(1) 140 col(1)+W 140+H]);
    addGuidance(m,   [col(2) 140 col(2)+W 140+H], here);
    addControl(m,    [col(3) 140 col(3)+W 140+H], here);
    addAllocation(m, [col(4) 140 col(4)+W 140+H]);
    if is_vrx
        addThrusters(m,  [col(5) 140 col(5)+W 140+H]);
        addNavigation(m, [col(5) 420 col(5)+W 420+H]);
        addPerceptionRos(m, [col(1) 420 col(1)+W 420+H], here);
        addModePub(m,    [col(2) 420 col(2)+W 420+H]);
        plant = 'Thrusters';
    else
        addMotionModel(m, [col(5) 140 col(5)+W 140+H]);
        addPerceptionSim(m, [col(1) 420 col(1)+W 420+H], here);
        plant = 'MotionModel';
    end
    addGcs(m,     [col(3) 420 col(3)+W 420+H]);
    addLogging(m, [col(4) 420 col(4)+W 420+H]);

    for k = 1:4, L(m, sprintf('Mission/%d', k),    sprintf('Guidance/%d', k)); end
    for k = 1:8, L(m, sprintf('Guidance/%d', k),   sprintf('Control/%d', k)); end
    for k = 1:3, L(m, sprintf('Control/%d', k),    sprintf('Allocation/%d', k)); end
    for k = 1:3, L(m, sprintf('Allocation/%d', k), sprintf('%s/%d', plant, k)); end

    paint(m);
    if is_vrx
        txt = ['텀프로젝트 — KABOAT 종합임무 자율 주행 (가제보 해양누리 월드)' newline newline ...
               '실행 전 (WSL) : bash run_all.sh   — 가제보 + 배 풀기 + 인지 노드 둘' newline ...
               '그 다음 Run. GCS 창은 모니터링 전용이다 (규정 4.2(12) — 조종하지 않는다).' newline newline ...
               'Mission(Stateflow) → Guidance → Control → Allocation → Thrusters' newline ...
               '되먹임 : Navigation(GPS·오도메트리) · Perception(/tp/* 인지 값) — 태그로 들어온다'];
    else
        txt = ['텀프로젝트 — KABOAT 종합임무 자율 주행 (오프라인 운동방정식)' newline newline ...
               'TP_auto_vrx 와 두 자리만 다르다 — Perception 이 정답을 대신 내고(PercepSim),' newline ...
               'Thrusters·가제보·Navigation 대신 MotionModel 이 있다. 나머지는 블록 하나까지 같다.' newline ...
               '값은 TP_auto_setup.m 에서 고친다. 코스 좌표의 원본은 TP_course.m 이다.'];
    end
    add_block('built-in/Note', [m '/n1'], 'Position', [60 -90 60 -90], 'Text', txt);
    save_system(m, fullfile(here, [m '.slx']));
    fprintf('  %s 생성\n', m);
end

% =====================================================================
% 공통 헬퍼
% =====================================================================
function s = onoff(b)
    if b, s = 'on'; else, s = 'off'; end
end

function ss = newSub(m, name, pos, ins, outs)
    ss = [m '/' name];
    add_block('built-in/Subsystem', ss, 'Position', pos);
    for k = 1:numel(ins)
        y = 60 + (k-1)*60;
        add_block('simulink/Sources/In1', [ss '/' ins{k}], 'Port', num2str(k), 'Position', [20 y 50 y+14]);
    end
    for k = 1:numel(outs)
        y = 60 + (k-1)*60;
        add_block('simulink/Sinks/Out1', [ss '/' outs{k}], 'Port', num2str(k), 'Position', [1400 y 1430 y+14]);
    end
end

function C(sys, name, value, x, y)
    add_block('simulink/Sources/Constant', [sys '/' name], 'Position', [x y x+110 y+30], 'Value', value);
end

function addFcn(sys, name, pos, code, params)
%ADDFCN  MATLAB Function 블록. params 에 적은 인자는 Parameter (워크스페이스 변수) 로 바꾼다
    if nargin < 5, params = {}; end
    add_block('simulink/User-Defined Functions/MATLAB Function', [sys '/' name], 'Position', pos);
    ch = sfroot().find('-isa','Stateflow.EMChart','Path',[sys '/' name]);
    ch.Script = code;
    for k = 1:numel(params)
        d = ch.find('-isa','Stateflow.Data','Name', params{k});
        if isempty(d), error('build_tp_auto:param', '%s/%s 에 인자 %s 가 없다', sys, name, params{k}); end
        d.Scope = 'Parameter';
    end
    set_param([sys '/' name], 'Position', pos);
end

function addFcnFile(sys, name, pos, here, params)
    if nargin < 5, params = {}; end
    code = fileread(fullfile(here, 'blocks', [name '.m']));
    addFcn(sys, name, pos, code, params);
end

function G(sys, tag, x, y)
    nm = ['Go_' tag];
    add_block('simulink/Signal Routing/Goto', [sys '/' nm], ...
              'Position', [x y x+90 y+24], 'GotoTag', tag, 'TagVisibility', 'global', 'ShowName', 'off');
end

function nm = F(sys, tag, x, y)
    nm = ['Fr_' tag];   k = 1;
    while getSimulinkBlockHandle([sys '/' nm]) > 0
        k = k + 1;   nm = sprintf('Fr_%s_%d', tag, k);
    end
    add_block('simulink/Signal Routing/From', [sys '/' nm], ...
              'Position', [x y x+80 y+24], 'GotoTag', tag, 'ShowName', 'off');
end

function L(sys, src, dst)
    add_line(sys, src, dst, 'autorouting', 'on');
end

function feed(sys, fcn, tags, x0, y0)
%FEED  태그 여럿을 From 으로 꺼내 함수의 1, 2, 3 ... 번 입력에 꽂는다
    for k = 1:numel(tags)
        f = F(sys, tags{k}, x0, y0 + (k-1)*40);
        L(sys, [f '/1'], sprintf('%s/%d', fcn, k));
    end
end

function emit(sys, fcn, tags, x0, y0)
%EMIT  함수의 1, 2, 3 ... 번 출력을 태그로 내보낸다 ('' 은 건너뛴다)
    for k = 1:numel(tags)
        if isempty(tags{k}), continue; end
        G(sys, tags{k}, x0, y0 + (k-1)*40);
        L(sys, sprintf('%s/%d', fcn, k), ['Go_' tags{k} '/1']);
    end
end

function paint(m)
%  과목의 색 규약 (_tools/gnc_colour.m) — 미션 보라 · 유도 파랑 · 제어 초록 · 배분 노랑 · ROS 연보라 · 계측 회색
    c = {'Mission','[0.85 0.78 0.95]'; 'Guidance','[0.75 0.85 1.0]'; 'Control','[0.78 0.93 0.78]'; ...
         'Allocation','[1.0 0.95 0.70]'; 'Thrusters','[0.92 0.85 0.98]'; 'Navigation','[0.92 0.85 0.98]'; ...
         'Perception','[0.92 0.85 0.98]'; 'ModePub','[0.92 0.85 0.98]'; 'MotionModel','[0.80 0.95 0.85]'; ...
         'GCS','[0.90 0.90 0.90]'; 'Logging','[0.90 0.90 0.90]'};
    for k = 1:size(c, 1)
        b = [m '/' c{k,1}];
        if getSimulinkBlockHandle(b) > 0
            try, set_param(b, 'BackgroundColor', c{k,2}); catch, end
        end
    end
end

% =====================================================================
% Mission (보라) — Stateflow 차트 하나가 전 구간을 돌린다
%   들어오는 것 (태그) : valid · done · at_pt · hold_ok · exit_ok · bay_ok · bay_in · s_dir
%   나가는 것 (포트)   : mode · sb · bay_sel · odir   — 한 스텝 늦춰 유도로 (대수 루프 차단, 8주차와 같다)
% =====================================================================
function addMission(m, pos)
    ss = newSub(m, 'Mission', pos, {}, {'mode','sb','bay_sel','odir'});
    add_block('sflib/Chart', [ss '/MissionFSM'], 'Position', [400 40 700 460]);
    ch = sfroot().find('-isa','Stateflow.Chart','Path',[ss '/MissionFSM']);
    ch.ActionLanguage = 'MATLAB';
    ch.ChartUpdate    = 'DISCRETE';
    ch.SampleTime     = 'Ts_tp';

    ins = {'valid','done','at_pt','hold_ok','exit_ok','bay_ok','bay_in','s_dir'};
    for k = 1:numel(ins)
        d = Stateflow.Data(ch);  d.Name = ins{k};  d.Scope = 'Input';  d.Port = k;  d.DataType = 'double';
    end
    outs = {'mode','sb','bay_sel','odir'};
    for k = 1:numel(outs)
        d = Stateflow.Data(ch);  d.Name = outs{k};  d.Scope = 'Output';  d.Port = k;  d.DataType = 'double';
    end
    d = Stateflow.Data(ch);  d.Name = 'tc';  d.Scope = 'Local';  d.DataType = 'double';
    prm = {'Ts_tp','dock_look_min','dock_look_max','dock_bay_fb'};
    for k = 1:numel(prm)
        d = Stateflow.Data(ch);  d.Name = prm{k};  d.Scope = 'Parameter';  d.DataType = 'double';
    end

    %  상태 열넷 — 이름이 곧 GCS 에 뜨는 모드 이름이다 (TP_auto_setup 의 mode_names 와 같은 순서)
    %  en: 들어가는 순간 한 번 (모드 번호),  du: 머무는 동안 매 스텝 (타이머)
    S = struct();
    lay = { ...  이름            번호  x    y    글
        'Init',         0,   40,  40, 'en: mode = 0; sb = 1; bay_sel = dock_bay_fb; odir = 1;'
        'GateFollow',   1,   40, 150, 'en: mode = 1;'
        'HoldWP1',      2,   40, 260, 'en: mode = 2;'
        'DockLook',     3,   40, 370, ['en: mode = 3; tc = 0;' newline 'du: tc = tc + Ts_tp;']
        'DockApproach', 4,   40, 500, 'en: mode = 4;'
        'DockCrab',     5,   40, 610, 'en: mode = 5;'
        'DockStay',     6,   40, 720, ['en: mode = 6; tc = 0;' newline 'du: tc = tc + Ts_tp;']
        'DockExit',     7,  420, 720, 'en: mode = 7;'
        'SearchGo',     8,  420, 580, 'en: mode = 8;'
        'SearchOrbit',  9,  420, 440, 'en: mode = 9;'
        'WP2Go',       10,  420, 300, 'en: mode = 10;'
        'HoldWP2',     11,  420, 170, 'en: mode = 11;'
        'ObstacleRun', 12,  420,  40, 'en: mode = 12;'
        'Finish',      13,  760,  40, 'en: mode = 13;'};
    for k = 1:size(lay, 1)
        s = Stateflow.State(ch);
        s.LabelString = [lay{k,1} newline lay{k,5}];
        s.Position = [lay{k,3} lay{k,4} 230 80];
        S.(lay{k,1}) = s;
    end

    td = Stateflow.Transition(ch);
    td.Destination = S.Init;   td.DestinationOClock = 0;
    td.SourceEndPoint = [155 10];   td.MidPoint = [155 25];

    tr = { ...   부터            로               조건 {동작}
        'Init',         'GateFollow',   '[valid > 0.5]'
        'GateFollow',   'HoldWP1',      '[done > 0.5]'
        'HoldWP1',      'DockLook',     '[hold_ok > 0.5]'
        'DockLook',     'DockApproach', '[bay_ok > 0.5 && at_pt > 0.5 && tc >= dock_look_min]{bay_sel = bay_in;}'
        'DockLook',     'DockApproach', '[tc >= dock_look_max]{bay_sel = dock_bay_fb;}'
        'DockApproach', 'DockCrab',     '[at_pt > 0.5]'
        'DockCrab',     'DockStay',     '[at_pt > 0.5]'
        'DockStay',     'DockExit',     '[tc >= 6]'
        'DockExit',     'SearchGo',     '[at_pt > 0.5]'
        'SearchGo',     'SearchOrbit',  '[done > 0.5]{odir = s_dir;}'
        'SearchOrbit',  'SearchGo',     '[exit_ok > 0.5 && sb < 2.5]{sb = sb + 1;}'
        'SearchOrbit',  'WP2Go',        '[exit_ok > 0.5 && sb > 2.5]'
        'WP2Go',        'HoldWP2',      '[done > 0.5]'
        'HoldWP2',      'ObstacleRun',  '[hold_ok > 0.5]'
        'ObstacleRun',  'Finish',       '[done > 0.5]'};
    for k = 1:size(tr, 1)
        t = Stateflow.Transition(ch);
        a = S.(tr{k,1});   b = S.(tr{k,2});
        t.Source = a;   t.Destination = b;
        pa = a.Position;   pb = b.Position;
        if abs(pa(1) - pb(1)) < 1           % 같은 열 — 위아래로
            if pb(2) > pa(2), t.SourceOClock = 6; t.DestinationOClock = 0;
            else,             t.SourceOClock = 0; t.DestinationOClock = 6; end
        else                                % 다른 열 — 옆으로
            if pb(1) > pa(1), t.SourceOClock = 3; t.DestinationOClock = 9;
            else,             t.SourceOClock = 9; t.DestinationOClock = 3; end
        end
        if strcmp(tr{k,1}, 'DockLook') && contains(tr{k,3}, 'dock_look_max')
            t.SourceOClock = 7;  t.DestinationOClock = 11;          % 둘째 전이는 비켜 그린다
        end
        if strcmp(tr{k,1}, 'SearchOrbit') && strcmp(tr{k,2}, 'SearchGo')
            t.SourceOClock = 7;  t.DestinationOClock = 11;
        end
        t.LabelString = tr{k,3};
    end
    an = Stateflow.Annotation(ch);
    an.Text = ['KABOAT 종합임무 사슬 — 출발 → 항로추종 → WP1 → 도킹 → 탐색(3 색) → WP2 → 장애물 → 종료' newline ...
               '깃발(done · at_pt · hold_ok · exit_ok)은 유도가 계산한다. 판단은 이 차트만 한다.' newline ...
               'bay_sel : 인지가 고른 베이 (못 고르면 대체 베이),  odir : 탐색 선회 방향 (+1 우현 · -1 좌현)'];
    an.Position = [760 300 420 120];

    %  입력 — 태그로 꺼낸다
    for k = 1:numel(ins)
        f = F(ss, ins{k}, 200, 60 + (k-1)*50);
        L(ss, [f '/1'], sprintf('MissionFSM/%d', k));
    end
    %  출력 — 한 스텝 늦춰 포트로, 그리고 태그로 (GCS · 로깅 · ROS 발행이 읽는다)
    ic = {'0', '1', 'dock_bay_fb', '1'};
    for k = 1:4
        y = 60 + (k-1)*100;
        add_block('simulink/Discrete/Unit Delay', [ss '/Dly_' outs{k}], 'Position', [900 y 960 y+40], ...
                  'InitialCondition', ic{k}, 'SampleTime', 'Ts_tp');
        L(ss, sprintf('MissionFSM/%d', k), ['Dly_' outs{k} '/1']);
        set_param([ss '/' outs{k}], 'Position', [1100 y+10 1130 y+24]);
        L(ss, ['Dly_' outs{k} '/1'], [outs{k} '/1']);
        G(ss, outs{k}, 1100, y + 50);
        L(ss, ['Dly_' outs{k} '/1'], ['Go_' outs{k} '/1']);
    end
    set_param([ss '/Dly_mode'], 'Description', ...
        '대수 루프 차단 — 차트가 낸 mode 가 유도로 가고, 유도가 낸 깃발이 다시 차트로 들어온다 (8주차 ModeDly 와 같다)');
end

% =====================================================================
% Guidance (파랑) — 경로 LOS · 궤도 벡터필드 · 정지점, 그리고 모드에 맞는 것을 고른다
% =====================================================================
function addGuidance(m, pos, here)
    outs = {'psi_d','u_ff','x_ref','y_ref','gate_p','u_lim','v_lim','en'};
    ss = newSub(m, 'Guidance', pos, {'mode','sb','bay_sel','odir'}, outs);
    in = {'mode','sb','bay_sel','odir'};
    for k = 1:4
        G(ss, ['g_' in{k}], 120, 60 + (k-1)*60);
        set_param([ss '/Go_g_' in{k}], 'TagVisibility', 'local');
        L(ss, [in{k} '/1'], ['Go_g_' in{k} '/1']);
    end

    addFcnFile(ss, 'PathLOS', [500 40 700 300], here, ...
               {'PATH_X','PATH_Y','PATH_N','PATH_U','PATH_D','PATH_R','R_sw','gov_prm','orbit_r','corner_prm'});
    feed(ss, 'PathLOS', {'g_mode','g_sb','x_n','y_n','psi','obs_d','s_dir'}, 300, 40);
    emit(ss, 'PathLOS', {'psi_los','u_los','done','wp_idx','d_end'}, 800, 40);

    addFcnFile(ss, 'OrbitVF', [500 360 700 600], here, ...
               {'ORB_C','ORB_NEXT','orbit_r','orbit_pc','orbit_exit','orbit_turns','orbit_u'});
    feed(ss, 'OrbitVF', {'g_mode','g_sb','g_odir','x_n','y_n'}, 300, 360);
    emit(ss, 'OrbitVF', {'psi_lo','u_lo','turns','exit_ok','r_orbit'}, 800, 360);

    addFcnFile(ss, 'StationRef', [500 660 700 960], here, ...
               {'STA_P','R_at','U_at','E_at','R_exit','hold_prm','Ts_tp','at_hold'});
    feed(ss, 'StationRef', {'g_mode','g_bay_sel','x_n','y_n','psi','u','v'}, 300, 660);
    emit(ss, 'StationRef', {'xs','ys','psi_s','u_ls','v_ls','at_pt','hold_ok','hold_t'}, 800, 660);

    addFcnFile(ss, 'RefSelect', [1050 300 1250 760], here);
    feed(ss, 'RefSelect', {'g_mode','x_n','y_n','psi','psi_los','u_los','psi_lo','u_lo', ...
                           'xs','ys','psi_s','u_ls','v_ls'}, 900, 300);
    for k = 1:8
        L(ss, sprintf('RefSelect/%d', k), [outs{k} '/1']);
    end
    %  태그로도 — GCS 가 명령 대비 실제를 그린다 (D4 ~ D7)
    tg = {'psi_d','u_ff','x_ref','y_ref','gate_p','u_lim','v_lim','en'};
    for k = 1:numel(tg)
        G(ss, tg{k}, 1450, 300 + (k-1)*40);
        L(ss, sprintf('RefSelect/%d', k), ['Go_' tg{k} '/1']);
    end
    %  이 함수들 안의 기억(persistent)은 경로 번호 · 바퀴 수 · 정지 시간 — 모드가 바뀌면 스스로 비운다
    for g = {'Go_g_mode','Go_g_sb','Go_g_bay_sel','Go_g_odir'}
        set_param([ss '/' g{1}], 'TagVisibility', 'local');
    end
end

% =====================================================================
% Control (초록) — 바깥 고리 (위치 P) + 안쪽 고리 (속도 PI 둘 · 선수각 P–D)
%   6주차·8주차 OuterLoop · InnerLoop 와 같은 구조. PI 는 Simulink PID 블록(이산)이다
% =====================================================================
function addControl(m, pos, here)
    ins = {'psi_d','u_ff','x_ref','y_ref','gate_p','u_lim','v_lim','en'};
    ss = newSub(m, 'Control', pos, ins, {'X','Y','N'});

    %  바깥 고리
    addFcnFile(ss, 'OuterLoop', [260 40 440 420], here, {'Kp_x','Kp_y'});
    L(ss, 'x_ref/1',  'OuterLoop/1');
    L(ss, 'y_ref/1',  'OuterLoop/2');
    f = F(ss, 'x_n', 120, 600);   L(ss, [f '/1'], 'OuterLoop/3');
    f = F(ss, 'y_n', 120, 640);   L(ss, [f '/1'], 'OuterLoop/4');
    f = F(ss, 'psi', 120, 680);   L(ss, [f '/1'], 'OuterLoop/5');
    L(ss, 'gate_p/1', 'OuterLoop/6');
    L(ss, 'u_ff/1',   'OuterLoop/7');
    L(ss, 'u_lim/1',  'OuterLoop/8');
    L(ss, 'v_lim/1',  'OuterLoop/9');
    G(ss, 'u_cmd', 520, 0);    L(ss, 'OuterLoop/1', 'Go_u_cmd/1');
    G(ss, 'v_cmd', 520, 440);  L(ss, 'OuterLoop/2', 'Go_v_cmd/1');

    %  전후 속도 PI → X
    add_block('simulink/Math Operations/Sum', [ss '/SumU'], 'Inputs', '+-', 'Position', [560 60 590 90]);
    L(ss, 'OuterLoop/1', 'SumU/1');
    f = F(ss, 'u', 440, 120);  L(ss, [f '/1'], 'SumU/2');
    addPI(ss, 'PI_u', 'Kp_u', 'Ki_u', '2*F_max', [660 50 760 110], false);
    L(ss, 'SumU/1', 'PI_u/1');

    %  횡 속도 PI → Y   (정지점 모드에서만 — gate_p 가 0 이면 적분기를 0 으로 되돌린다)
    add_block('simulink/Math Operations/Sum', [ss '/SumV'], 'Inputs', '+-', 'Position', [560 200 590 230]);
    L(ss, 'OuterLoop/2', 'SumV/1');
    f = F(ss, 'v', 440, 260);  L(ss, [f '/1'], 'SumV/2');
    add_block('simulink/Math Operations/Product', [ss '/GateV'], 'Position', [620 195 650 235]);
    L(ss, 'SumV/1', 'GateV/1');   L(ss, 'gate_p/1', 'GateV/2');
    addPI(ss, 'PI_v', 'Kp_v', 'Ki_v', 'F_bow_max', [700 190 800 250], true);
    L(ss, 'GateV/1', 'PI_v/1');
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [ss '/NotStation'], ...
              'relop', '<', 'const', '0.5', 'Position', [560 300 620 330]);
    L(ss, 'gate_p/1', 'NotStation/1');
    L(ss, 'NotStation/1', 'PI_v/2');
    set_param([ss '/PI_v'], 'Description', ...
        ['경로·궤도 모드(gate_p = 0)에서는 적분기를 0 으로 붙잡는다. 오차만 끊으면 적분기가 마지막 값에 얼어' ...
         ' 선수추진기가 계속 민다 (8주차 2026-11-01 측정 — 베이 뒷벽을 뚫었다)']);

    %  선수각 P–D → N  (게인은 양수, 마이너스는 합산점에 — 4주차 규약)
    add_block('simulink/Math Operations/Sum', [ss '/SumPsi'], 'Inputs', '+-', 'Position', [560 400 590 430]);
    L(ss, 'psi_d/1', 'SumPsi/1');
    f = F(ss, 'psi', 440, 440);  L(ss, [f '/1'], 'SumPsi/2');
    add_block('simulink/User-Defined Functions/Fcn', [ss '/Ssa'], 'Expr', 'atan2(sin(u), cos(u))', ...
              'Position', [620 395 710 435]);
    L(ss, 'SumPsi/1', 'Ssa/1');
    add_block('simulink/Math Operations/Gain', [ss '/Kp_psi'], 'Gain', 'Kp_psi', 'Position', [740 395 800 435]);
    L(ss, 'Ssa/1', 'Kp_psi/1');
    f = F(ss, 'r', 620, 480);
    add_block('simulink/Math Operations/Gain', [ss '/Kd_psi'], 'Gain', 'Kd_psi', 'Position', [740 475 800 515]);
    L(ss, [f '/1'], 'Kd_psi/1');
    add_block('simulink/Math Operations/Sum', [ss '/SumN'], 'Inputs', '+-', 'Position', [840 420 870 450]);
    L(ss, 'Kp_psi/1', 'SumN/1');   L(ss, 'Kd_psi/1', 'SumN/2');
    add_block('simulink/Discontinuities/Saturation', [ss '/SatN'], 'UpperLimit', 'N_max', ...
              'LowerLimit', '-N_max', 'Position', [900 415 950 455]);
    L(ss, 'SumN/1', 'SatN/1');

    %  en — Init(모드 0)에서는 힘을 내지 않는다
    srcs = {'PI_u/1', 'PI_v/1', 'SatN/1'};   nm = {'EnX','EnY','EnN'};   o = {'X','Y','N'};
    for k = 1:3
        y = 60 + (k-1)*180;
        add_block('simulink/Math Operations/Product', [ss '/' nm{k}], 'Position', [1100 y 1130 y+40]);
        L(ss, srcs{k}, [nm{k} '/1']);
        L(ss, 'en/1',  [nm{k} '/2']);
        L(ss, [nm{k} '/1'], [o{k} '/1']);
        G(ss, ['cmd_' o{k}], 1250, y + 60);
        L(ss, [nm{k} '/1'], ['Go_cmd_' o{k} '/1']);
    end
end

function addPI(sys, name, P, I, lim, pos, reset)
%ADDPI  이산 PI (Simulink PID Controller 블록) — 출력 포화 + 클램핑 반포화
    add_block('simulink/Continuous/PID Controller', [sys '/' name], 'Position', pos);
    set_param([sys '/' name], 'Controller', 'PI', 'TimeDomain', 'Discrete-time', 'SampleTime', 'Ts_tp', ...
              'IntegratorMethod', 'Forward Euler', 'P', P, 'I', I, ...
              'LimitOutput', 'on', 'UpperSaturationLimit', lim, 'LowerSaturationLimit', ['-(' lim ')'], ...
              'AntiWindupMode', 'clamping');
    if reset
        set_param([sys '/' name], 'ExternalReset', 'level');
    end
end

% =====================================================================
% Allocation (노랑) — 요구 힘 → 추진기 셋 (6주차 배분식, 수동 조종 실습과 같은 식)
% =====================================================================
function addAllocation(m, pos)
    ss = newSub(m, 'Allocation', pos, {'X','Y','N'}, {'FL','FR','FB'});
    addFcn(ss, 'Alloc', [300 40 480 300], [ ...
'function [FL, FR, FB] = Alloc(X, Y, N, alloc_prm)'                               newline ...
'%#codegen'                                                                      newline ...
'% 추력 배분 — 세 추진기로 나눈다 (6주차 W06 의 배분식 그대로)'                     newline ...
'%      X = FL + FR'                                                             newline ...
'%      Y = FB                           횡력은 선수추진기만 낸다'                 newline ...
'%      N = (FL - FR)*b + l3*FB'                                                 newline ...
'%    선수추진기가 횡력을 내면 요 모멘트 l3*FB 가 딸려 온다. 그 몫을 좌·우'          newline ...
'%    추진기가 되받아 빼야 선수각이 돌지 않는다 — 아래 N - l3*FB 가 그것이다.'       newline ...
'b = alloc_prm(1);  l3 = alloc_prm(2);  Fmax = alloc_prm(3);  Fbmax = alloc_prm(4);' newline ...
'FB = min(max(Y, -Fbmax), Fbmax);'                                               newline ...
'M  = N - l3*FB;'                                                                newline ...
'FL = X/2 + M/(2*b);'                                                            newline ...
'FR = X/2 - M/(2*b);'                                                            newline ...
'FL = min(max(FL, -Fmax), Fmax);'                                                newline ...
'FR = min(max(FR, -Fmax), Fmax);'], {'alloc_prm'});
    L(ss, 'X/1', 'Alloc/1');   L(ss, 'Y/1', 'Alloc/2');   L(ss, 'N/1', 'Alloc/3');
    tg = {'FL','FR','FB'};
    for k = 1:3
        L(ss, sprintf('Alloc/%d', k), [tg{k} '/1']);
        G(ss, tg{k}, 700, 40 + (k-1)*60);
        L(ss, sprintf('Alloc/%d', k), ['Go_' tg{k} '/1']);
    end
end

% =====================================================================
% Thrusters (연보라) — 추력 셋을 가제보로 발행한다                          (vrx)
% =====================================================================
function addThrusters(m, pos)
    ss = newSub(m, 'Thrusters', pos, {'FL','FR','FB'}, {});
    side = {'left','right','bow'};   tag = {'L','R','B'};   in = {'FL','FR','FB'};
    for k = 1:3
        y = 40 + (k-1)*200;
        add_block('ros2lib/Blank Message', [ss '/Blank' tag{k}], 'Position', [120 y 230 y+40]);
        set_param([ss '/Blank' tag{k}], 'entityType','std_msgs/Float64', ...
                  'messageType','std_msgs/Float64', 'SampleTime','Ts_tp');
        add_block('simulink/Signal Routing/Bus Assignment', [ss '/Asg' tag{k}], 'Position', [360 y-10 420 y+100]);
        set_param([ss '/Asg' tag{k}], 'AssignedSignals','data');
        add_block('ros2lib/Publish', [ss '/Pub' tag{k}], 'Position', [540 y+15 650 y+55]);
        set_param([ss '/Pub' tag{k}], 'topicSource','Specify your own', ...
                  'topic', ['/wamv/thrusters/' side{k} '/thrust'], 'messageType','std_msgs/Float64');
        L(ss, ['Blank' tag{k} '/1'], ['Asg' tag{k} '/1']);
        L(ss, [in{k} '/1'],          ['Asg' tag{k} '/2']);
        L(ss, ['Asg' tag{k} '/1'],   ['Pub' tag{k} '/1']);
    end
end

% =====================================================================
% ModePub (연보라) — 지금 모드를 /tp/mode 로 알린다. 인지 노드가 보고 무엇을 볼지 고른다 (vrx)
%   **제어명령이 아니다.** 인지 노드가 카메라 처리를 모드에 맞게 켜고 끄는 데만 쓴다
% =====================================================================
function addModePub(m, pos)
    ss = newSub(m, 'ModePub', pos, {}, {});
    f = F(ss, 'mode', 40, 60);
    add_block('ros2lib/Blank Message', [ss '/Blank'], 'Position', [120 120 230 160]);
    set_param([ss '/Blank'], 'entityType','std_msgs/Float64', 'messageType','std_msgs/Float64', 'SampleTime','Ts_tp');
    add_block('simulink/Signal Routing/Bus Assignment', [ss '/Asg'], 'Position', [300 50 360 160]);
    set_param([ss '/Asg'], 'AssignedSignals','data');
    add_block('ros2lib/Publish', [ss '/Pub'], 'Position', [440 80 550 120]);
    set_param([ss '/Pub'], 'topicSource','Specify your own', 'topic','/tp/mode', 'messageType','std_msgs/Float64');
    L(ss, 'Blank/1', 'Asg/1');   L(ss, [f '/1'], 'Asg/2');   L(ss, 'Asg/1', 'Pub/1');
end

% =====================================================================
% Perception (연보라, vrx) — ROS 2 인지 노드의 값 넷을 받는다
% =====================================================================
function addPerceptionRos(m, pos, here)
    ss = newSub(m, 'Perception', pos, {}, {});
    topics = {'/tp/dock_bay', '/tp/search_dir', '/tp/obs_min', '/tp/gate_brg'};
    nm = {'Bay', 'Sdir', 'Obs', 'Gate'};
    add_block('simulink/Sources/Digital Clock', [ss '/Clk'], 'Position', [520 20 580 50], 'SampleTime','Ts_tp');
    addFcnFile(ss, 'PercepFresh', [700 20 900 560], here, {'search_def'});
    L(ss, 'Clk/1', 'PercepFresh/1');
    for k = 1:4
        y = 40 + (k-1)*130;
        add_block('ros2lib/Subscribe', [ss '/Sub' nm{k}], 'Position', [60 y 190 y+60]);
        set_param([ss '/Sub' nm{k}], 'topicSource','Specify your own', 'topic', topics{k}, ...
                  'messageType','std_msgs/Float64', 'sampleTime','Ts_tp');
        add_block('simulink/Signal Routing/Bus Selector', [ss '/Sel' nm{k}], 'Position', [300 y+30 340 y+60]);
        set_param([ss '/Sel' nm{k}], 'OutputSignals', 'data');
        L(ss, ['Sub' nm{k} '/2'], ['Sel' nm{k} '/1']);
        L(ss, ['Sub' nm{k} '/1'], sprintf('PercepFresh/%d', 2*k));
        L(ss, ['Sel' nm{k} '/1'], sprintf('PercepFresh/%d', 2*k + 1));
    end
    f = F(ss, 'sb', 520, 600);   L(ss, [f '/1'], 'PercepFresh/10');
    emit(ss, 'PercepFresh', {'bay_in','bay_ok','s_dir','s_meas','obs_d','gate_brg'}, 1000, 40);
end

% =====================================================================
% Perception (연보라, offline) — 정답을 대신 낸다. 출력 태그는 VRX 와 같다
% =====================================================================
function addPerceptionSim(m, pos, here)
    ss = newSub(m, 'Perception', pos, {}, {});
    addFcnFile(ss, 'PercepSim', [400 40 600 400], here, {'OBS_C','dock_truth_e','search_def','obs_fov'});
    feed(ss, 'PercepSim', {'mode','sb','x_n','y_n','psi'}, 200, 40);
    emit(ss, 'PercepSim', {'bay_in','bay_ok','s_dir','s_meas','obs_d','gate_brg'}, 700, 40);
end

% =====================================================================
% Navigation (연보라, vrx) — GPS → 위치,  오도메트리 → 선수각·속도  (수동 조종 실습과 같은 식)
% =====================================================================
function addNavigation(m, pos)
    ss = newSub(m, 'Navigation', pos, {}, {});
    add_block('ros2lib/Subscribe', [ss '/GpsSub'], 'Position', [60 60 190 120]);
    set_param([ss '/GpsSub'], 'topicSource','Specify your own', ...
        'topic','/wamv/sensors/gps/gps/fix', 'messageType','sensor_msgs/NavSatFix', 'sampleTime','Ts_tp');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelGps'], 'Position', [280 150 330 250]);
    set_param([ss '/SelGps'], 'OutputSignals', 'latitude,longitude');
    add_block('ros2lib/Subscribe', [ss '/OdomSub'], 'Position', [60 330 190 390]);
    set_param([ss '/OdomSub'], 'topicSource','Specify your own', ...
        'topic','/wamv/sensors/position/ground_truth_odometry', 'messageType','nav_msgs/Odometry', ...
        'sampleTime','Ts_tp');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelOdom'], 'Position', [280 290 330 760]);
    set_param([ss '/SelOdom'], 'OutputSignals', ...
        ['pose.pose.position.x,pose.pose.position.y,' ...
         'pose.pose.orientation.x,pose.pose.orientation.y,' ...
         'pose.pose.orientation.z,pose.pose.orientation.w,' ...
         'twist.twist.linear.x,twist.twist.linear.y,twist.twist.angular.z']);
    addFcn(ss, 'Nav', [520 40 720 980], [ ...
'function [x_n, y_n, psi, u, v, r, x_true, y_true, valid] = Nav(gps_new, odo_new, lat, lon, ex, ey, qx, qy, qz, qw, bx, by, wz, lat0_tp, lon0_tp, d_gps)' newline ...
'%#codegen'                                                                      newline ...
'% 항법 — 센서 값을 NED 항법량으로 바꾼다 (텀프로젝트 실습 TP_manual 의 Nav 와 같은 식)'  newline ...
'%   위치 (x_n, y_n)        GPS 위도·경도 → 월드 원점 기준 북·동 [m] → 안테나에서 선체 중심으로' newline ...
'%   선수각 psi · 속도 u v r  오도메트리 (ENU → NED)'                              newline ...
'%   참값 (x_true, y_true)  오도메트리의 위치. **비교·채점용으로만** 쓴다'          newline ...
'persistent seen_gps seen_odo'                                                   newline ...
'if isempty(seen_gps), seen_gps = false; seen_odo = false; end'                  newline ...
'if gps_new, seen_gps = true; end'                                               newline ...
'if odo_new, seen_odo = true; end'                                               newline ...
'valid = double(seen_gps && seen_odo);'                                          newline ...
'yaw = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz));'                         newline ...
'p   = pi/2 - yaw;'                                                              newline ...
'psi = atan2(sin(p), cos(p));'                                                   newline ...
'u =  bx;   v = -by;   r = -wz;'                                                 newline ...
'x_true = ey;   y_true = ex;'                                                    newline ...
'a  = 6378137.0;  e2 = 6.69437999014e-3;'                                        newline ...
's2 = sind(lat0_tp)^2;'                                                          newline ...
'Rm = a*(1 - e2)/(1 - e2*s2)^1.5;'                                               newline ...
'Rn = a/sqrt(1 - e2*s2);'                                                        newline ...
'xa = (lat - lat0_tp)*pi/180*Rm;'                                                newline ...
'ya = (lon - lon0_tp)*pi/180*Rn*cosd(lat0_tp);'                                  newline ...
'x_n = xa + d_gps*cos(psi);'                                                     newline ...
'y_n = ya + d_gps*sin(psi);'                                                     newline ...
'if valid < 0.5'                                                                 newline ...
'    x_n = 0; y_n = 0; psi = 0; u = 0; v = 0; r = 0; x_true = 0; y_true = 0;'   newline ...
'end'], {'lat0_tp','lon0_tp','d_gps'});
    L(ss, 'GpsSub/1',  'Nav/1');
    L(ss, 'OdomSub/1', 'Nav/2');
    L(ss, 'GpsSub/2',  'SelGps/1');
    L(ss, 'OdomSub/2', 'SelOdom/1');
    for k = 1:2, L(ss, sprintf('SelGps/%d', k),  sprintf('Nav/%d', k+2)); end
    for k = 1:9, L(ss, sprintf('SelOdom/%d', k), sprintf('Nav/%d', k+4)); end
    emit(ss, 'Nav', {'x_n','y_n','psi','u','v','r','x_true','y_true','valid'}, 860, 60);
end

% =====================================================================
% MotionModel (초록, offline) — 3 자유도 운동방정식 + 적분기 (6주차와 같은 계수)
% =====================================================================
function addMotionModel(m, pos)
    ss = newSub(m, 'MotionModel', pos, {'FL','FR','FB'}, {});
    addFcn(ss, 'EOM', [260 30 430 340], [ ...
'function xdot = EOM(s, FL, FR, FB, usv_p)'                                       newline ...
'%#codegen'                                                                      newline ...
'% 3 자유도 운동방정식 (NED).  s = [u v r x_n y_n psi]'''                         newline ...
'p = usv_p;'                                                                     newline ...
'u = s(1);  v = s(2);  r = s(3);  psi = s(6);'                                   newline ...
'm_s = p(1);  Izz = p(2);  Xu = p(3);  Xuu = p(4);  Yv = p(5);  Yvv = p(6);'     newline ...
'Nr = p(7);  Nrr = p(8);  b_h = p(9);  l3 = p(10);'                              newline ...
'X = FL + FR;   Y = FB;   N = (FL - FR)*b_h + l3*FB;'                            newline ...
'Dx = (Xu + Xuu*abs(u))*u;  Dy = (Yv + Yvv*abs(v))*v;  Dn = (Nr + Nrr*abs(r))*r;' newline ...
'du = (X - Dx)/m_s + v*r;'                                                       newline ...
'dv = (Y - Dy)/m_s - u*r;'                                                       newline ...
'dr = (N - Dn)/Izz;'                                                             newline ...
'xdot = [du; dv; dr; u*cos(psi) - v*sin(psi); u*sin(psi) + v*cos(psi); r];'], {'usv_p'});
    add_block('simulink/Continuous/Integrator', [ss '/Integ'], 'Position', [500 165 540 205], ...
              'InitialCondition', 'x0_tp');
    addFcn(ss, 'States', [620 30 780 230], [ ...
'function [x_n, y_n, psi, u, v, r] = States(s)'                                   newline ...
'%#codegen'                                                                      newline ...
'u = s(1);  v = s(2);  r = s(3);'                                                newline ...
'x_n = s(4);  y_n = s(5);'                                                       newline ...
'psi = atan2(sin(s(6)), cos(s(6)));']);
    add_block('simulink/Signal Routing/Goto', [ss '/Go_s'], 'Position', [620 260 700 284], ...
              'GotoTag', 's_mm', 'TagVisibility', 'local');
    add_block('simulink/Signal Routing/From', [ss '/Fr_s'], 'Position', [60 40 140 64], 'GotoTag', 's_mm');
    L(ss, 'Fr_s/1', 'EOM/1');
    L(ss, 'FL/1', 'EOM/2');   L(ss, 'FR/1', 'EOM/3');   L(ss, 'FB/1', 'EOM/4');
    L(ss, 'EOM/1', 'Integ/1');
    %  적분기 뒤에 Zero-Order Hold — 여기서부터 아래(유도·판단·제어)가 모두 제어 주기 Ts_tp 로 돈다.
    %  없으면 ode4 의 중간 계산마다 MATLAB Function 이 불려 타이머·바퀴 수가 네 번씩 쌓인다
    add_block('simulink/Discrete/Zero-Order Hold', [ss '/ZOH'], 'Position', [560 265 600 295], 'SampleTime', 'Ts_tp');
    L(ss, 'Integ/1', 'ZOH/1');
    L(ss, 'ZOH/1', 'States/1');
    L(ss, 'Integ/1', 'Go_s/1');
    emit(ss, 'States', {'x_n','y_n','psi','u','v','r'}, 880, 30);
    %  운동방정식에는 GPS 와 참값의 구분이 없다 — 같은 값을 참값 태그에도 건다
    G(ss, 'x_true', 880, 300);   L(ss, 'States/1', 'Go_x_true/1');
    G(ss, 'y_true', 880, 340);   L(ss, 'States/2', 'Go_y_true/1');
    C(ss, 'One', '1', 700, 400);
    G(ss, 'valid', 880, 400);    L(ss, 'One/1', 'Go_valid/1');
end

% =====================================================================
% GCS (회색) — 신호 묶음을 TP_gcs_auto.m 에 넘긴다 (모니터링 전용)
% =====================================================================
function tags = busTags()
%  GCS · Logging 이 받는 신호 묶음. **순서가 곧 계약이다** — TP_gcs_auto.m 머리말의 표와 같다
    tags = {'x_n','y_n','psi','u','v','r','FL','FR','FB','cmd_X','cmd_Y','cmd_N','x_true','y_true','valid', ...
            'mode','psi_d','u_cmd','v_cmd','x_ref','y_ref','gate_p','sb','bay_sel','odir','turns','obs_d', ...
            'wp_idx','hold_t','s_meas','bay_ok','gate_brg'};
end

function addGcs(m, pos)
    ss = newSub(m, 'GCS', pos, {}, {});
    tags = busTags();   n = numel(tags);
    add_block('simulink/Signal Routing/Mux', [ss '/Mux'], 'Inputs', num2str(n + 1), ...
              'Position', [220 30 228 30 + (n + 1)*40]);
    for k = 1:n
        f = F(ss, tags{k}, 60, 30 + (k-1)*40);
        L(ss, [f '/1'], sprintf('Mux/%d', k));
    end
    add_block('simulink/Sources/Digital Clock', [ss '/Clk'], 'Position', [60 30+n*40 130 55+n*40], ...
              'SampleTime','Ts_tp');
    L(ss, 'Clk/1', sprintf('Mux/%d', n + 1));
    add_block('simulink/Discrete/Zero-Order Hold', [ss '/Hold'], 'Position', [300 600 340 630], ...
              'SampleTime', 'Ts_tp');
    addFcn(ss, 'GcsFcn', [440 580 600 660], [ ...
'function ok = GcsFcn(bus)'                                                       newline ...
'%#codegen'                                                                      newline ...
'% GCS 창(위성지도 · 임무 상태판 · 실시간 플롯)을 부른다 — TP_gcs_auto.m'          newline ...
'% 그림은 코드 생성 대상이 아니므로 extrinsic 으로 부른다. **값을 돌려받지 않는다** — 모니터링 전용' newline ...
'coder.extrinsic(''TP_gcs_auto'');'                                              newline ...
'ok = 1;'                                                                        newline ...
sprintf('TP_gcs_auto(bus(1:%d), bus(%d));', n, n + 1)]);
    add_block('simulink/Sinks/Terminator', [ss '/End'], 'Position', [680 610 700 630]);
    add_block('simulink/Signal Routing/Goto', [ss '/Go_bus_tp'], 'Position', [440 700 530 724], ...
              'GotoTag', 'bus_tp', 'TagVisibility', 'global');
    L(ss, 'Mux/1', 'Hold/1');
    L(ss, 'Hold/1', 'GcsFcn/1');
    L(ss, 'Hold/1', 'Go_bus_tp/1');
    L(ss, 'GcsFcn/1', 'End/1');
end

function addLogging(m, pos)
    ss = newSub(m, 'Logging', pos, {}, {});
    f = F(ss, 'bus_tp', 60, 60);
    add_block('simulink/Sinks/To Workspace', [ss '/log_tp'], 'Position', [220 55 320 90]);
    set_param([ss '/log_tp'], 'VariableName','log_tp', 'SaveFormat','Timeseries', 'SampleTime','Ts_tp');
    L(ss, [f '/1'], 'log_tp/1');
    tags = busTags();
    txt = 'log_tp 의 열 순서';
    for k = 1:numel(tags), txt = sprintf('%s\n%2d %s', txt, k, tags{k}); end
    txt = sprintf('%s\n%2d t', txt, numel(tags) + 1);
    add_block('built-in/Note', [ss '/n'], 'Position', [60 140 60 140], 'Text', txt);
end
