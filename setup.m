function setup(what)
%SETUP  텀프로젝트 모델 준비 — 경로 · 설정 · (없으면) 모델 생성 · 모델 열기
%
%   setup              VRX 모델(TP_auto_vrx)을 연다.   먼저 WSL 에서 bash run_all.sh
%   setup offline      오프라인 모델(TP_auto_offline)을 연다 — 가제보 없이 임무 흐름을 본다
%   setup rebuild      모델 둘을 처음부터 다시 만든다
%                      (blocks/*.m 이나 빌더가 모델보다 새것이면 그냥 setup 도 저절로 다시 만든다)
%
%   채점자는 이 한 줄 뒤 Run 만 누르면 된다 (요구조건 4-E2).
%   절대경로를 쓰지 않는다 — 이 파일이 있는 폴더를 기준으로 찾는다.

if nargin < 1, what = 'vrx'; end
here = fileparts(mfilename('fullpath'));
md = fullfile(here, 'matlab');
addpath(md);
cd(md);
evalin('base', 'TP_auto_setup');

need = {'TP_auto_offline.slx', 'TP_auto_vrx.slx'};
doBuild = strcmpi(what, 'rebuild') || ~all(cellfun(@(f) isfile(fullfile(md, f)), need));
if ~doBuild
    %  블록 코드(blocks/*.m)나 빌더가 모델보다 새것이면 저절로 다시 만든다 —
    %  블록 코드는 모델을 만들 때 모델 안에 복사되므로, 고친 뒤 다시 만들지 않으면 옛 코드로 돈다
    src = [dir(fullfile(md, 'blocks', '*.m')); dir(fullfile(md, 'build_tp_auto.m'))];
    mdl = cellfun(@(f) dir(fullfile(md, f)), need, 'UniformOutput', false);   mdl = [mdl{:}];
    if max([src.datenum]) > min([mdl.datenum])
        fprintf('블록 코드가 모델보다 새것이다 — ');
        doBuild = true;
    end
end
if doBuild
    fprintf('모델을 만든다 (1 ~ 2 분) ...\n');
    build_tp_auto();
end
if strcmpi(what, 'offline')
    open_system(fullfile(md, 'TP_auto_offline.slx'));
    fprintf('\nTP_auto_offline 을 열었다 — Run 을 누르면 가제보 없이 전 구간을 돈다 (빨리 감기)\n');
else
    open_system(fullfile(md, 'TP_auto_vrx.slx'));
    fprintf(['\nTP_auto_vrx 를 열었다.\n' ...
             '  1) WSL 에서  bash run_all.sh   (가제보 + 배 풀기 + 인지 노드)\n' ...
             '  2) 이 모델의 Run\n' ...
             '  끝나면 명령창에 점수표가 찍히고 runs/ 에 기록이 남는다.  5 회 집계 : TP_trials\n']);
end
end
