
% Configuration
controller = 3;          % 1 Pure Pursuit, 2 Stanley, 3 PID
estimator  = 2;          % 1 EKF, 2 particle filter (MCL)
seeds      = [1 2 3];    % one noise seed per run
% ----------------------------------------------------

mdl = 'autonomous_amr';
here = fileparts(mfilename('fullpath'));
addpath(here);
out = fullfile(here, 'project_results_out');
if ~exist(out, 'dir'), mkdir(out); end
load_system(fullfile(here, [mdl '.slx']));
assignin('base', 'AMR_DISABLE_LIVE_VIEW', true);   % no animation in batch

report = fopen(fullfile(out, 'results_summary.txt'), 'w');
csv = fopen(fullfile(out, 'all_runs.csv'), 'w');
fprintf(csv, ['task,run,success,time_s,rms_lane_mm,max_lane_mm,outer_touches,' ...
    'centre_touches,min_clearance_mm,collision,lane_changes,detect1_m,detect2_m,' ...
    'rms_yawrate_radps,max_heading_deg,loc_rmse_x_mm,loc_rmse_y_mm\n']);
names = {'Pure Pursuit', 'Stanley', 'PID'};
est = {'EKF', 'Particle filter (MCL)'};
say(report, 'Controller: %s | Localization: %s\n', names{controller}, est{estimator});

best = nan(1, 2);
for task = 1:2
    P = robot_params(task);
    say(report, '\n=============== TASK %d ===============\n', task);
    for run = 1:numel(seeds)
        log = run_model(mdl, task, controller, estimator, seeds(run));
        m = measure(log, P);
        M(run) = m;
        fprintf(csv, '%d,%d,%d,%.2f,%.1f,%.1f,%d,%d,%.1f,%d,%d,%.2f,%.2f,%.3f,%.2f,%.1f,%.1f\n', ...
            task, run, m.success, m.time, m.rms_lane, m.max_lane, m.outer, m.centre, ...
            m.clear, m.collision, m.changes, m.detect(1), m.detect(2), ...
            m.rms_w, m.max_th, m.loc_x, m.loc_y);
        if run == 1, save_figures(log, P, task, out); end
    end

    say(report, '7.1 Task success\n');
    say(report, '    Successful runs: %d of %d\n', sum([M.success]), numel(seeds));
    say(report, '7.2 Navigation quality (worst of the runs)\n');
    say(report, '    Lane keeping error: RMS %.1f mm, max %.1f mm\n', max([M.rms_lane]), max([M.max_lane]));
    say(report, '    Touches on outer tape: %d\n', max([M.outer]));
    if task == 1
        pts = max([M.outer]);
        say(report, '    Penalty: %d mark(s)  (3 touches = 1 mark)\n', floor(pts/3));
    else
        c = max([M.centre]); o = max([M.outer]);
        say(report, '    Touches on centre tape during lane changes: %d\n', c);
        say(report, '    Penalty if centre tape is NOT counted: %d mark(s)\n', floor(o/3));
        say(report, '    Penalty if centre tape IS counted:     %d mark(s)\n', floor((o + c)/3));
        say(report, '    Obstacle avoidance: collisions %d, smallest gap %.0f mm, lane changes %d\n', ...
            sum([M.collision]), min([M.clear]), min([M.changes]));
        d = reshape([M.detect], 2, []);
        say(report, '    Range when each lane change started: %.2f m and %.2f m\n', mean(d(1,:)), mean(d(2,:)));
    end
    say(report, '    Stability: RMS yaw-rate command %.3f rad/s, max heading %.1f deg\n', ...
        max([M.rms_w]), max([M.max_th]));
    say(report, '7.3 Completion time\n');
    for run = 1:numel(seeds)
        say(report, '    Run %d: %.2f s\n', run, M(run).time);
    end
    t = [M.time]; t = t([M.success] == 1);
    if ~isempty(t), best(task) = min(t); end
    say(report, '    Best successful time: %.2f s\n', best(task));
    say(report, 'State estimation error (RMS, mean of runs): X %.1f mm, Y %.1f mm\n', ...
        mean([M.loc_x]), mean([M.loc_y]));
    clear M
end
say(report, '\nCombined best time (Task 1 + Task 2): %.2f s\n', sum(best));
say(report, 'These are SIMULATION results. Hardware runs must be measured separately.\n');
fclose(report); fclose(csv);
evalin('base', 'clear AMR_DISABLE_LIVE_VIEW noise_seed');
fprintf('\nSaved in %s\n', out);


% ================= helper functions =================
function log = run_model(mdl, task, controller, estimator, seed)
% Run the Simulink model once with the chosen selector values.
assignin('base', 'noise_seed', seed);
in = Simulink.SimulationInput(mdl);
in = in.setBlockParameter([mdl '/TaskSelect__1_Task1__2_Task2'], 'Value', num2str(task));
in = in.setBlockParameter([mdl '/ControllerSelect__1_PP__2_Stanley__3_PID'], 'Value', num2str(controller));
in = in.setBlockParameter([mdl '/EstimatorSelect__1_EKF__2_Markov'], 'Value', num2str(estimator));
r = sim(in);
log.x    = to_rows(r.get('log_x'), 8);
log.xhat = to_rows(r.get('log_xhat'), 3);
log.meas = to_rows(r.get('log_meas'), 10);
log.cmd  = to_rows(r.get('log_cmd'), 2);
log.ctl  = to_rows(r.get('log_ctl'), 9);
end

function a = to_rows(a, n)
% Turn a logged signal into one row per time step.
a = squeeze(a);
if size(a, 2) ~= n, a = a.'; end
end

function m = measure(log, P)
% All numbers use the TRUE simulated pose. First sample is the empty delay.
x = log.x(2:end,:); xh = log.xhat(2:end,:); ctl = log.ctl(2:end,:);
cmd = log.cmd(2:end,:); meas = log.meas(2:end,:);
X = x(:,1); Y = x(:,2); th = x(:,3); mode = ctl(:,1);
moving = x(:,4) > 0.01;

i0 = find(moving, 1); i1 = find(mode == 3, 1);
m.time = NaN;
if ~isempty(i0) && ~isempty(i1), m.time = (i1 - i0)*P.Ts; end
m.changes = ctl(end,8);

follow = moving & mode == 1;
e = Y(follow) - ctl(follow,6);
m.rms_lane = 1000*sqrt(mean(e.^2));
m.max_lane = 1000*max(abs(e));

% Tape touches: each wheel, each time it first overlaps a tape
half = (P.tape_w + P.tire_w)/2;
m.outer = 0; m.centre = 0;
for side = [-1 1]
    wy = Y + side*P.wheel_y*cos(th);
    for j = 1:P.n_lines
        hit = abs(wy - P.lines(j)) < half;
        n = sum(diff([0; double(hit)]) == 1);
        if P.n_lines == 3 && P.lines(j) == 0
            m.centre = m.centre + n;
        else
            m.outer = m.outer + n;
        end
    end
end

% Smallest gap between the robot body outline and the obstacles
a = linspace(P.body(1), P.body(2), 60); b = linspace(-P.body(3), P.body(3), 60);
px = [a a P.body(1)*ones(1,60) P.body(2)*ones(1,60)];
py = [-P.body(3)*ones(1,60) P.body(3)*ones(1,60) b b];
gap = inf;
for j = 1:P.n_obs
    o = P.obs(j,:);
    for i = 1:5:numel(X)
        gx = X(i) + cos(th(i))*px - sin(th(i))*py;
        gy = Y(i) + sin(th(i))*px + cos(th(i))*py;
        d = hypot(max(max(o(1)-gx, 0), gx-o(2)), max(max(o(3)-gy, 0), gy-o(4)));
        gap = min(gap, min(d));
    end
end
m.clear = 1000*gap;
m.collision = double(gap <= 0);
m.success = double(~isempty(i1) && ~any(mode == 4) && ~m.collision && m.changes == P.n_obs);

% Range reading at the moment each lane change started
starts = find(diff(double(mode == 2)) == 1) + 1;
m.detect = [NaN NaN];
for k = 1:min(2, numel(starts)), m.detect(k) = meas(starts(k), 10); end

m.rms_w = sqrt(mean(cmd(:,2).^2));
m.max_th = max(abs(th))*180/pi;
m.loc_x = 1000*sqrt(mean((xh(moving,1) - X(moving)).^2));
m.loc_y = 1000*sqrt(mean((xh(moving,2) - Y(moving)).^2));
end

function save_figures(log, P, task, out)
% Path on the road, and the main signals against time.
x = log.x(2:end,:); xh = log.xhat(2:end,:); n = size(x,1); t = (1:n)'*P.Ts;
f = figure('Visible', 'off'); hold on
for j = 1:P.n_lines, plot([0 10], P.lines(j)*[1 1], 'k', 'LineWidth', 2); end
for j = 1:P.n_obs
    o = P.obs(j,:); patch(o([1 2 2 1]), o([3 3 4 4]), [0.8 0.5 0.25]);
end
plot(x(:,1), x(:,2), 'b'); plot(xh(:,1), xh(:,2), 'r--');
xlabel('X (m)'); ylabel('Y (m)'); title(sprintf('Task %d path: true (blue), estimate (red)', task));
print(f, fullfile(out, sprintf('task%d_path.png', task)), '-dpng'); close(f)
f = figure('Visible', 'off');
subplot(3,1,1); plot(t, log.cmd(2:end,1)); ylabel('speed (m/s)'); title(sprintf('Task %d', task))
subplot(3,1,2); plot(t, log.cmd(2:end,2)); ylabel('yaw rate (rad/s)')
subplot(3,1,3); plot(t, log.meas(2:end,10)); ylabel('range (m)'); xlabel('t (s)')
print(f, fullfile(out, sprintf('task%d_signals.png', task)), '-dpng'); close(f)
end

function say(fid, varargin)
fprintf(varargin{:});
fprintf(fid, varargin{:});
end
