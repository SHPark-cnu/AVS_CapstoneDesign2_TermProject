function T = TP_trials(what, R, stamp, mdl)
%TP_TRIALS  반복 시행 집계표 (요구조건 8-1 의 11 번, 계획서 C1) — 평균 ± 표준편차
%   점수 열은 TP_score 의 **예상 점수**(사전 점검)다. 발표·보고서에는 "자체 점검 기준" 으로 적는다
%
%   TP_trials                 지금까지의 시행을 표로 찍는다 (runs/trials.csv)
%   T = TP_trials('table')    같은 것을 table 로 받는다
%   TP_trials('add', R, stamp, mdl)   한 줄 더한다 — TP_auto_stop 이 시행마다 부른다
%
%   표에 넣는 시행은 **VRX 모델, 동기 점검 k ≤ 1.08** 인 것뿐이다 (TP_manual 실습과 같은 기준).
%   오프라인 시행도 csv 에는 남지만 집계에서는 뺀다.
%
%   5 회를 하는 법 — 시행마다 가제보를 새로 띄운다 (출발선에서 연속 주행이 조건이다)
%     WSL :  bash stop.sh && bash run_all.sh      →  MATLAB : Run  →  끝나면 반복

here = fileparts(mfilename('fullpath'));
f = fullfile(here, '..', 'runs', 'trials.csv');
if nargin < 1, what = 'table'; end

switch what
    case 'add'
        hdr = ~isfile(f);
        if ~isfolder(fileparts(f)), mkdir(fileparts(f)); end
        fid = fopen(f, 'a');
        if hdr
            fprintf(fid, ['stamp,model,k_sync,t_finish,contacts,mission_score,A,B,A1,A2,A3,A4,A5,A6,' ...
                          'B1,B2,B3,B4,bay_right,crab_eh,crab_u,crab_v,rms_psi_deg,rms_u,rms_v,rms_pos,cmin,' ...
                          't_gate,t_wp1,t_dock,t_search,t_wp2,t_obs\n']);
        end
        sg = seg_times(R);
        fprintf(fid, '%s,%s,%.3f,%.1f,%d,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.2f,%.3f,%.1f,%.2f,%.3f,%.3f,%.3f,%.2f,%s\n', ...
                stamp, mdl, R.k_sync, R.t_finish, R.ncontact, R.mission_score, R.A, R.B, ...
                R.A1, R.A2, R.A3, R.A4, R.A5, R.A6, R.B1, R.B2, R.B3, R.B4, R.bay_right, ...
                R.crab_eh, R.crab_u, R.crab_v, R.rms(1)*180/pi, R.rms(2), R.rms(3), R.rms(4), R.cmin, ...
                strjoin(arrayfun(@(v) sprintf('%.1f', v), sg, 'UniformOutput', false), ','));
        fclose(fid);
        T = [];
    otherwise
        if ~isfile(f), fprintf('아직 시행 기록이 없다 (%s)\n', f); T = []; return; end
        T = readtable(f, 'TextType', 'string');
        use = contains(T.model, "_vrx") & T.k_sync <= 1.08;
        fprintf('\n반복 시행 집계 (사전 점검 · 예상 점수) — VRX · k ≤ 1.08 인 시행 %d 회 (전체 %d 줄)\n', sum(use), height(T));
        if ~any(use), return; end
        U = T(use, :);
        disp(U(:, {'stamp','t_finish','contacts','mission_score','A','B','B3','rms_pos'}));
        col = {'t_finish','초 — 완료 시간'; 'contacts','회 — 접촉'; 'mission_score','초 — 임무점수'; ...
               'A','점 — 구간 완수 (40)'; 'B','점 — 완주·방식 (20)'; ...
               't_gate','초 — 1 구간 항로추종 끝'; 't_wp1','초 — WP1 판정'; 't_dock','초 — 도크에서 나옴'; ...
               't_search','초 — 탐색 끝'; 't_wp2','초 — WP2 판정'; 't_obs','초 — 종료 게이트'; ...
               'rms_psi_deg','° — D4 선수각 RMS'; 'rms_u','m/s — D5 전진 RMS'; 'rms_v','m/s — D6 횡 RMS'; ...
               'rms_pos','m — D7 위치 RMS'; 'cmin','m — 선체 최소 여유'};
        fprintf('\n%-14s %10s %10s %10s %10s   %s\n', '항목', '평균', '표준편차', '최소', '최대', '');
        for k = 1:size(col, 1)
            v = U.(col{k,1});   v = v(isfinite(v));
            if isempty(v), continue; end
            fprintf('%-14s %10.2f %10.2f %10.2f %10.2f   %s\n', col{k,1}, mean(v), std(v), min(v), max(v), col{k,2});
        end
        fprintf('\n성공률 — 게이트 6/6 %d/%d · WP 둘 %d/%d · 도킹 8/8 %d/%d · 탐색 9/9 %d/%d · 무접촉 %d/%d · 완주(B1) %d/%d\n', ...
                sum(U.A1 == 6), height(U), sum(U.A2 + U.A3 == 8), height(U), sum(U.A4 == 8), height(U), ...
                sum(U.A5 == 9), height(U), sum(U.contacts == 0), height(U), sum(U.B1 == 8), height(U));
end
end

function sg = seg_times(R)
%  구간 시각 여섯 — 항로추종 끝 · WP1 판정 · 도크에서 나옴 · 탐색 끝 · WP2 판정 · 종료 게이트
s = R.seg;   sg = nan(1, 6);
pick = @(m) s(find(s(:, 1) == m, 1), 2);
q = {2, 3, 8, 10, 12};
for k = 1:5
    v = pick(q{k});
    if ~isempty(v), sg(k) = v; end
end
sg(6) = R.t_finish;
end
