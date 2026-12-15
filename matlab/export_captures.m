function export_captures(mdl)
%EXPORT_CAPTURES  발표·README 용 Simulink 캡처를 docs/ 에 PNG 로 저장한다.
%   export_captures              % TP_auto_vrx 기준
%   export_captures('TP_auto_offline')
%
%   만드는 그림 (docs/)
%     simulink_top.png         최상위 모델
%     simulink_mission.png     Mission 서브시스템 (차트 + 출력 지연)
%     stateflow_mission.png    Stateflow 차트 MissionFSM
%     simulink_guidance.png    Guidance
%     simulink_control.png     Control
%     simulink_allocation.png  Allocation
%
%   모델을 실행하지 않고 그림만 뽑는다. 모델 파일은 바꾸지 않는다.

    if nargin < 1, mdl = 'TP_auto_vrx'; end
    here = fileparts(mfilename('fullpath'));          % .../matlab
    root = fileparts(here);                           % 저장소 루트
    out  = fullfile(root, 'docs');
    if ~exist(out, 'dir'), mkdir(out); end
    addpath(here);

    slx = fullfile(here, [mdl '.slx']);
    if ~exist(slx, 'file')
        error('export_captures:noModel', ...
            '%s 가 없습니다. 먼저 setup 을 실행해 모델을 만드세요.', slx);
    end
    wasLoaded = bdIsLoaded(mdl);
    load_system(slx);
    cleanup = onCleanup(@() closeIfNew(mdl, wasLoaded));

    shots = { ...
        mdl,                         'simulink_top'; ...
        [mdl '/Mission'],            'simulink_mission'; ...
        [mdl '/Guidance'],           'simulink_guidance'; ...
        [mdl '/Control'],            'simulink_control'; ...
        [mdl '/Allocation'],         'simulink_allocation'};

    nOk = 0;
    for k = 1:size(shots, 1)
        sys  = shots{k, 1};
        file = fullfile(out, [shots{k, 2} '.png']);
        try
            print(['-s' sys], '-dpng', '-r200', file);
            fprintf('  저장  %s\n', file);  nOk = nOk + 1;
        catch e
            fprintf(2, '  실패  %s : %s\n', sys, e.message);
        end
    end

    % Stateflow 차트 — 차트 안쪽(상태 그림)을 그대로 뽑는다
    chartPath = [mdl '/Mission/MissionFSM'];
    file = fullfile(out, 'stateflow_mission.png');
    try
        print(['-s' chartPath], '-dpng', '-r200', file);
        fprintf('  저장  %s\n', file);  nOk = nOk + 1;
    catch
        try
            rt = sfroot;
            ch = rt.find('-isa', 'Stateflow.Chart', 'Path', chartPath);
            sfprint(ch, 'png', file);
            fprintf('  저장  %s\n', file);  nOk = nOk + 1;
        catch e2
            fprintf(2, '  실패  %s : %s\n', chartPath, e2.message);
        end
    end

    fprintf('완료 — %d 장을 %s 에 저장했습니다.\n', nOk, out);
end

function closeIfNew(mdl, wasLoaded)
    if ~wasLoaded && bdIsLoaded(mdl)
        close_system(mdl, 0);                         % 저장하지 않고 닫음
    end
end
