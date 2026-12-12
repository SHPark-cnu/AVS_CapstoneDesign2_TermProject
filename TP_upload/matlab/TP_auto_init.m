function TP_auto_init(mdl)
%TP_AUTO_INIT  자율 임무 모델의 InitFcn — Run 을 누르면 블록 파라미터를 읽기 전에 먼저 돈다
%
%   하는 일 (수동 조종 실습의 TP_manual_init 과 같은 순서)
%     1. 경로        이 폴더를 경로에 넣는다
%     2. 설정        TP_auto_setup 을 돌려 값을 베이스 워크스페이스에 깐다
%     3. VRX 준비    (`*_vrx` 만) Domain ID · 토픽 확인 · 인지 노드 확인 · RTF 측정 → 페이싱
%     4. GCS         위성지도 창을 **첫 스텝 전에** 세운다 (모니터링 전용)

mdl  = char(mdl);
here = fileparts(get_param(mdl, 'FileName'));
if isempty(here), here = fileparts(mfilename('fullpath')); end
addpath(here);

if ~isequal(getappdata(0, 'TP_skip_setup'), true)
    evalin('base', 'TP_auto_setup');
end
evalin('base', 'clear out log_tp');
setappdata(0, 'TP_gcs_model', mdl);
B = @(v) evalin('base', v);

if endsWith(mdl, '_vrx')
    dom = B('ros_domain_id');
    try
        prof = getpref('ROS_Toolbox', 'ROS_NetworkAddress_Profiles');
        dom_prof = double(prof{1}.DomainID);
    catch
        dom_prof = [];
    end
    if ~isempty(dom_prof) && dom_prof ~= str2double(dom)
        error('TP_auto:domain', ...
              ['Simulink ROS 프로필의 Domain ID 는 %d, TP_auto_setup 의 ros_domain_id 는 %s 이다.\n' ...
               '  Simulink 툴스트립 시뮬레이션 -> ROS 네트워크 에서 Domain ID 를 %s 로 바꾸고 다시 Run'], ...
              dom_prof, dom, dom);
    end
    setenv('ROS_DOMAIN_ID', dom);

    fprintf('\n[%s] VRX 준비 1/3 — ROS_DOMAIN_ID = %s, 토픽 확인\n', mdl, getenv('ROS_DOMAIN_ID'));
    tl   = ros2('topic', 'list');
    need = {'/wamv/thrusters/bow/thrust', '/wamv/sensors/gps/gps/fix', ...
            '/wamv/sensors/position/ground_truth_odometry'};
    miss = need(~ismember(need, tl));
    if ~isempty(miss)
        error('TP_auto:notopic', ...
              ['토픽이 보이지 않는다 : %s\n' ...
               '  - WSL 에서 bash run_all.sh 를 띄웠는가\n' ...
               '  - 띄운 터미널의 ROS_DOMAIN_ID 가 %s 인가'], strjoin(miss, ', '), dom);
    end
    fprintf('     OK — 토픽 %d 개 (선수추진기 · GPS · 오도메트리 있음)\n', numel(tl));

    fprintf('[%s] VRX 준비 2/3 — 인지 노드 확인\n', mdl);
    per = {'/tp/dock_bay', '/tp/search_dir', '/tp/obs_min'};
    pm  = per(~ismember(per, tl));
    if isempty(pm)
        fprintf('     OK — /tp/dock_bay · /tp/search_dir · /tp/obs_min 이 보인다\n');
    else
        warning('TP_auto:noperc', ...
            ['인지 토픽이 안 보인다 : %s\n' ...
             '  run_all.sh 가 인지 노드를 띄웠는지 본다 (로그 ~/tp_logs/). 이대로 돌면\n' ...
             '  도킹은 대체 베이(가운데), 탐색 방향은 규정표, 장애물 감속은 꺼진 채로 간다'], strjoin(pm, ', '));
    end

    fprintf('[%s] VRX 준비 3/3 — RTF 측정 (10 초, 그대로 기다릴 것)\n', mdl);
    nd = ros2node(sprintf('/tp_rtf_probe_%d', randi(9999)));
    sb = ros2subscriber(nd, need{3}, 'nav_msgs/Odometry');
    m0 = receive(sb, 15);   w = tic;
    t0 = double(m0.header.stamp.sec) + double(m0.header.stamp.nanosec)*1e-9;
    pause(10);
    m1 = receive(sb, 15);   tw = toc(w);
    t1 = double(m1.header.stamp.sec) + double(m1.header.stamp.nanosec)*1e-9;
    clear sb nd
    RTF = (t1 - t0)/tw;
    assignin('base', 'TP_RTF', RTF);
    set_param(mdl, 'EnablePacing', 'on', 'PacingRate', sprintf('%.3f', min(max(RTF, 0.1), 1.0)));
    assignin('base', 'animate_every', max(B('animate_every'), 0.5));
    fprintf('     배 위치 (북 %.2f, 동 %.2f) m,  RTF = %.3f — 이 값을 페이싱 비율로 둔다\n', ...
            m0.pose.pose.position.y, m0.pose.pose.position.x, RTF);
    if hypot(m0.pose.pose.position.y + 32, m0.pose.pose.position.x) > 3
        warning('TP_auto:start', ['배가 출발선(북 -32, 동 0)에서 3 m 넘게 떨어져 있다. 채점 시행은 출발선에서 ' ...
                 '시작해야 한다 — 가제보를 다시 띄울 것 (bash stop.sh → bash run_all.sh)']);
    end
end

setappdata(0, 'TP_gcs_on', logical(B('animate')));
TP_gcs_auto('init', mdl);
fprintf('[%s] GCS 준비 완료 — 모니터링 전용 (조종 입력 없음, 규정 4.2(12))\n', mdl);
end
