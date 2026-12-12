function R = TP_auto_stop(mdl)
%TP_AUTO_STOP  자율 임무 모델의 StopFcn — 추력을 0 으로 돌려놓고, 사전 점검하고, 시행 기록을 남긴다
%
%   1. (VRX) 추력 셋에 0 을 한 번 더 보낸다 — 가제보 추진기는 명령이 끊기면 마지막 값을 쥔다
%   2. GCS 가 쌓은 기록으로 TP_score 를 돌려 **예상 점수**를 낸다 (팀의 사전 점검 — 공식 채점 아님)
%   3. 결과를 세 곳에 남긴다
%        창     '사전 점검 결과' 창을 띄운다
%               (Run 버튼으로 돌린 모델의 콜백 출력은 명령창이 아니라 진단 뷰어로 갈 때가 있다 — 2026-12-05)
%        파일   runs/run_<날짜_시각>_<모델>.txt   점검표 글 그대로
%               runs/run_<날짜_시각>_<모델>.mat   기록 전부 (S) + 점검 결과 (R)
%               runs/trials.csv                   한 줄 요약 — TP_trials 가 5 회 집계표(C1)를 만든다
%        명령창 (보이면) 같은 글
%   다시 보려면 :  TP_score(TP_last, true)

mdl = char(mdl);
R = struct();
if endsWith(mdl, '_vrx')
    try
        nd = ros2node(sprintf('/tp_stop_%d', randi(9999)));
        for side = {'left', 'right', 'bow'}
            pb  = ros2publisher(nd, ['/wamv/thrusters/' side{1} '/thrust'], 'std_msgs/Float64');
            msg = ros2message(pb);   msg.data = 0;
            for k = 1:5, send(pb, msg); pause(0.05); end
        end
        clear pb nd
        fprintf('\n[%s] 추력 셋을 0 으로 돌려놓았다\n', mdl);
    catch e
        warning('TP_auto:stop', '추력 0 을 보내지 못했다 (%s)', e.message);
    end
end

S = TP_gcs_auto('result');
if isempty(S) || ~isfield(S, 'n') || S.n < 10
    fprintf('[%s] 기록이 거의 없다 — 사전 점검을 건너뛴다\n', mdl);
    return
end
txt = evalc('R = TP_score(S, true);');
if endsWith(mdl, '_vrx') && evalin('base', 'exist(''TP_RTF'',''var'')') == 1
    rtf = evalin('base', 'TP_RTF');
    R.k_sync = rtf/S.pace;
    txt = [txt sprintf('  동기 점검 : 모델 빠르기 %.3f · 가제보 RTF %.3f → k = %.3f  %s\n', S.pace, rtf, R.k_sync, ...
           ternary(R.k_sync > 1.08, '** 1.08 초과 — 이 시행은 집계에서 뺀다 (animate_every 를 올릴 것)', '(1.08 이하 — 정상)'))];
else
    R.k_sync = NaN;
end
txt = [txt sprintf('  GPS − 참값 : RMS %.3f m · 최대 %.3f m\n', sqrt(mean(S.gps_err.^2)), max(S.gps_err))];

here = fileparts(mfilename('fullpath'));
rd = fullfile(here, '..', 'runs');
if ~isfolder(rd), mkdir(rd); end
stamp = datestr(now, 'yyyymmdd_HHMMSS'); %#ok<TNOW1,DATST>
base = sprintf('run_%s_%s', stamp, mdl);
save(fullfile(rd, [base '.mat']), 'S', 'R');
fid = fopen(fullfile(rd, [base '.txt']), 'w', 'n', 'UTF-8');
fprintf(fid, '%s', txt);
fclose(fid);
TP_trials('add', R, stamp, mdl);
assignin('base', 'TP_last', S);
assignin('base', 'TP_last_score', R);
txt = [txt sprintf('  기록 저장 : runs/%s.mat · .txt   (5 회 집계 : TP_trials)\n', base)];

fprintf('%s', txt);
show_window(txt, base);
end

% =====================================================================
function show_window(txt, base)
%SHOW_WINDOW  점검표를 창 하나에 띄운다 — 고정폭 글꼴, 닫아도 파일에 남아 있다
try
    old = findall(0, 'Type', 'figure', 'Tag', 'TP_score');
    delete(old);
    f = figure('Name', ['사전 점검 결과 — ' base], 'NumberTitle', 'off', ...
               'Tag', 'TP_score', 'MenuBar', 'none', 'ToolBar', 'none', 'Color', 'w', ...
               'Position', [120 120 900 620]);
    uicontrol(f, 'Style', 'edit', 'Max', 2, 'Min', 0, 'Enable', 'inactive', ...
              'HorizontalAlignment', 'left', 'FontName', 'Malgun Gothic', 'FontSize', 11, ...
              'BackgroundColor', 'w', 'Units', 'normalized', 'Position', [0.01 0.01 0.98 0.98], ...
              'String', cellstr(splitlines(string(strtrim(txt)))));
    figure(f);
catch e
    warning('TP_auto:scorewin', '점검 결과 창을 띄우지 못했다 (%s) — runs/%s.txt 를 볼 것', e.message, base);
end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
