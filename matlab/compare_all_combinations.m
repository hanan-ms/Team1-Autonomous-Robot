function results = compare_all_combinations(options)

if nargin < 1 || isempty(options)
    options = struct();
end
options = set_default(options, 'NoiseSeed', 17);
options = set_default(options, 'ParticleSeed', options.NoiseSeed);
options = set_default(options, 'StopTime', '39.99');
options = set_default(options, 'ShowPlots', true);
options = set_default(options, 'ShowLiveVisualizer', true);
options = set_default(options, 'VisualizeCases', 1:12);
options = set_default(options, 'LiveViewPause_s', 0.015);
options = set_default(options, 'ModelName', 'autonomous_amr');
options = set_default(options, 'ModelFile', '');
options = set_default(options, 'OutputFolder', fullfile(fileparts(mfilename('fullpath')), 'comparison_results'));

root = fileparts(mfilename('fullpath'));
if isempty(root)
    root = pwd;
end
addpath(root, '-begin');

mdl = options.ModelName;
modelFile = resolve_existing_model(mdl, options.ModelFile, root);
if ~bdIsLoaded(mdl)
    if isempty(modelFile) || exist(modelFile, 'file') ~= 2
        error(['The existing model "%s.slx" was not found. This comparison file ' ...
               'does NOT build or recreate models. Open the already-built model, ' ...
               'or pass options.ModelFile with its full .slx path.'], mdl);
    end
    load_system(modelFile);
else
    loadedFile = get_param(mdl, 'FileName');
    if ~isempty(loadedFile)
        modelFile = loadedFile;
    end
end

% Make the support functions beside the already-built model available.
if ~isempty(modelFile)
    modelFolder = fileparts(modelFile);
    if exist(modelFolder, 'dir') == 7
        addpath(modelFolder, '-begin');
    end
end

% Required blocks are checked, never silently rebuilt.
taskBlock = [mdl '/TaskSelect__1_Task1__2_Task2'];
controllerBlock = [mdl '/ControllerSelect__1_PP__2_Stanley__3_PID'];
estimatorBlock = [mdl '/EstimatorSelect__1_EKF__2_Markov'];
% The original particle-MCL model has no MCLParticleSeed block or seed input.
% A later model revision may contain it, so support both versions.
particleSeedBlock = [mdl '/MCLParticleSeed'];
hasParticleSeedBlock = getSimulinkBlockHandle(particleSeedBlock) >= 0;
requiredBlocks = {taskBlock, controllerBlock, estimatorBlock};
if options.ShowLiveVisualizer
    requiredBlocks{end+1} = [mdl '/LiveVisualizer']; %#ok<AGROW>
end
for qb = 1:numel(requiredBlocks)
    if getSimulinkBlockHandle(requiredBlocks{qb}) < 0
        error(['The already-built model is missing required block "%s". ' ...
               'No automatic rebuild was attempted. Check that you opened the ' ...
               'unified particle-MCL model with the three selectors.'], ...
               requiredBlocks{qb});
    end
end

if options.ShowLiveVisualizer && exist('amr_live_view', 'file') ~= 2
    error(['ShowLiveVisualizer is enabled, but amr_live_view.m was not found. ' ...
           'Place it beside the existing model or add its folder to the MATLAB path.']);
end

% Fail before launching simulations if evaluation/report helpers are missing.
requiredFunctions = {'robot_params','evaluate_amr_run','write_course_evaluation_report'};
missingFunctions = requiredFunctions(cellfun(@(f) exist(f,'file') ~= 2, requiredFunctions));
if ~isempty(missingFunctions)
    error(['Missing comparison support function(s): %s. Place the listed .m files ' ...
           'beside compare_all_combinations.m or add their folder to the MATLAB path.'], ...
           strjoin(missingFunctions, ', '));
end
if ~isnumeric(options.VisualizeCases) || any(options.VisualizeCases < 1) || ...
        any(options.VisualizeCases > 12) || any(options.VisualizeCases ~= round(options.VisualizeCases))
    error('VisualizeCases must contain integer case numbers from 1 to 12.');
end
if ~isscalar(options.LiveViewPause_s) || ~isnumeric(options.LiveViewPause_s) || ...
        ~isfinite(options.LiveViewPause_s) || options.LiveViewPause_s < 0
    error('LiveViewPause_s must be a finite, nonnegative scalar.');
end

controllerNames = {'Pure Pursuit', 'Stanley', 'PID'};
estimatorNames = {'EKF', 'Markov'};

% Save and restore caller workspace variables, including visualizer options.
[hadNoiseSeed, oldNoiseSeed] = get_base_variable('noise_seed');
[hadDisableView, oldDisableView] = get_base_variable('AMR_DISABLE_LIVE_VIEW');
[hadViewPause, oldViewPause] = get_base_variable('AMR_LIVE_VIEW_PAUSE_S');
assignin('base', 'noise_seed', options.NoiseSeed);
assignin('base', 'AMR_DISABLE_LIVE_VIEW', ~options.ShowLiveVisualizer);
assignin('base', 'AMR_LIVE_VIEW_PAUSE_S', options.LiveViewPause_s);
cleanupObject = onCleanup(@() restore_base_variables( ...
    hadNoiseSeed, oldNoiseSeed, hadDisableView, oldDisableView, ...
    hadViewPause, oldViewPause)); %#ok<NASGU>

fprintf('Using existing Simulink model: %s\n', mdl);
if hasParticleSeedBlock
    fprintf('Particle initialization seed: %d (model seed block detected).\n', options.ParticleSeed);
else
    fprintf(['Legacy particle-MCL interface detected: no MCLParticleSeed block. ' ...
             'The existing estimator initialization will be used unchanged; ' ...
             'NoiseSeed still controls simulated sensor noise.\n']);
end
if options.ShowLiveVisualizer
    fprintf('Live visualizer: ON (cases %s; frame pause %.3f s)\n', ...
        mat2str(options.VisualizeCases), options.LiveViewPause_s);
else
    fprintf('Live visualizer: OFF\n');
end

if exist(options.OutputFolder, 'dir') ~= 7
    mkdir(options.OutputFolder);
end

nCases = 2*3*2;
Task = zeros(nCases,1);
Controller = cell(nCases,1);
Estimator = cell(nCases,1);
Success = false(nCases,1);
Completed = false(nCases,1);
FaultStop = false(nCases,1);
LaneChanges = zeros(nCases,1);
RMSPositionError_m = nan(nCases,1);
MaxPositionError_m = nan(nCases,1);
RMSXEstimationError_m = nan(nCases,1);
RMSYEstimationError_m = nan(nCases,1);
RMSHeadingError_deg = nan(nCases,1);
RMSLaneCenterError_m = nan(nCases,1);
MaxLaneCenterError_m = nan(nCases,1);
OuterTapeTouches = zeros(nCases,1);             % backward-compatible alias
CentreTapeCrossings = zeros(nCases,1);           % backward-compatible alias
LeftWheelTapeContactEvents = zeros(nCases,1);
RightWheelTapeContactEvents = zeros(nCases,1);
OuterTapeContactEvents = zeros(nCases,1);
CentreTapeContactEvents = zeros(nCases,1);
TapeContactPoints = zeros(nCases,1);
TapeContactPenaltyEquivalent_marks = zeros(nCases,1);
TapeContactPenaltyWholeMarks = zeros(nCases,1);
RoadBoundaryViolation = false(nCases,1);
RoadBoundaryViolationEvents = zeros(nCases,1);
TimeWithinRoad_pct = nan(nCases,1);
MaxRoadBoundaryExcess_m = zeros(nCases,1);
MinBodyObstacleClearance_m = nan(nCases,1);
MinWheelObstacleClearance_m = nan(nCases,1);
MinCasterObstacleClearance_m = nan(nCases,1);
MinObstacleClearance_m = nan(nCases,1);
CollisionComponent = repmat({'none'},nCases,1);
Collision = false(nCases,1);
CollisionEvents = zeros(nCases,1);
MaxObstaclePenetration_m = zeros(nCases,1);
CameraUpdateCount = zeros(nCases,1);
CameraValidRate_pct = nan(nCases,1);
UltrasonicUpdateCount = zeros(nCases,1);
UltrasonicReturnRate_pct = nan(nCases,1);
CourseTaskPass = false(nCases,1);
CompletionTime_s = nan(nCases,1);
SimulatedTime_s = nan(nCases,1);
WallClockTime_s = nan(nCases,1);
MeanForwardSpeed_mps = nan(nCases,1);
RMSYawRateCommand_rps = nan(nCases,1);
Status = repmat({'Not run'},nCases,1);
ErrorMessage = repmat({''},nCases,1);
runData = cell(nCases,1);

caseNo = 0;
for task = 1:2
    P = robot_params(task);
    for controller = 1:3
        for estimator = 1:2
            caseNo = caseNo + 1;
            Task(caseNo) = task;
            Controller{caseNo} = controllerNames{controller};
            Estimator{caseNo} = estimatorNames{estimator};

            fprintf('\n[%02d/%02d] Task %d | %s | %s\n', ...
                caseNo, nCases, task, controllerNames{controller}, estimatorNames{estimator});

            try
                % Enable the live dashboard for the selected case numbers.
                showThisCase = options.ShowLiveVisualizer && ...
                    any(options.VisualizeCases == caseNo);
                assignin('base', 'AMR_DISABLE_LIVE_VIEW', ~showThisCase);
                drawnow;

                % Clear possible base-workspace leftovers before this run.
                evalin('base', 'clear log_x log_xhat log_meas log_cmd log_ctl');

                simIn = Simulink.SimulationInput(mdl);
                simIn = simIn.setBlockParameter(taskBlock, 'Value', num2str(task));
                simIn = simIn.setBlockParameter(controllerBlock, 'Value', num2str(controller));
                simIn = simIn.setBlockParameter(estimatorBlock, 'Value', num2str(estimator));
                if hasParticleSeedBlock
                    simIn = simIn.setBlockParameter(particleSeedBlock, 'Value', ...
                        num2str(options.ParticleSeed));
                end
                simIn = simIn.setModelParameter( ...
                    'StopTime', options.StopTime, ...
                    'SimulationMode', 'normal', ...
                    'ReturnWorkspaceOutputs', 'on');
                simIn = simIn.setVariable('noise_seed', options.NoiseSeed);

                runTimer = tic;
                simOut = sim(simIn);
                wallTime = toc(runTimer);
                if showThisCase, drawnow; end

                [x, tx] = get_logged_signal(simOut, 'log_x', 8, P.Ts);
                if isempty(tx)
                    tx = get_simulation_time(simOut);
                end
                [xhat, ~] = get_logged_signal(simOut, 'log_xhat', 3, P.Ts);
                [meas, ~] = get_logged_signal(simOut, 'log_meas', 10, P.Ts);
                [cmd, ~] = get_logged_signal(simOut, 'log_cmd', 2, P.Ts);
                [ctl, ~] = get_logged_signal(simOut, 'log_ctl', 9, P.Ts);

                n = min([size(x,1), size(xhat,1), size(meas,1), size(ctl,1), size(cmd,1)]);
                if n < 2
                    error('Simulation returned too few samples. Check the To Workspace logs.');
                end
                x = x(1:n,:);
                xhat = xhat(1:n,:);
                ctl = ctl(1:n,:);
                cmd = cmd(1:n,:);
                meas = meas(1:n,:);
                if isempty(tx) || numel(tx) < n
                    time = (0:n-1)'*P.Ts;
                else
                    time = tx(1:n);
                end

                metrics = evaluate_amr_run(x, xhat, meas, cmd, ctl, time, P, task);
                metrics.WallClockTime_s = wallTime;

                Success(caseNo) = metrics.Success;
                Completed(caseNo) = metrics.Completed;
                FaultStop(caseNo) = metrics.FaultStop;
                LaneChanges(caseNo) = metrics.LaneChanges;
                RMSPositionError_m(caseNo) = metrics.RMSPositionError_m;
                MaxPositionError_m(caseNo) = metrics.MaxPositionError_m;
                RMSXEstimationError_m(caseNo) = metrics.RMSXEstimationError_m;
                RMSYEstimationError_m(caseNo) = metrics.RMSYEstimationError_m;
                RMSHeadingError_deg(caseNo) = metrics.RMSHeadingError_deg;
                RMSLaneCenterError_m(caseNo) = metrics.RMSLaneCenterError_m;
                MaxLaneCenterError_m(caseNo) = metrics.MaxLaneCenterError_m;
                OuterTapeTouches(caseNo) = metrics.OuterTapeTouches;
                CentreTapeCrossings(caseNo) = metrics.CentreTapeCrossings;
                LeftWheelTapeContactEvents(caseNo) = metrics.LeftWheelTapeContactEvents;
                RightWheelTapeContactEvents(caseNo) = metrics.RightWheelTapeContactEvents;
                OuterTapeContactEvents(caseNo) = metrics.OuterTapeContactEvents;
                CentreTapeContactEvents(caseNo) = metrics.CentreTapeContactEvents;
                TapeContactPoints(caseNo) = metrics.TapeContactPoints;
                TapeContactPenaltyEquivalent_marks(caseNo) = metrics.TapeContactPenaltyEquivalent_marks;
                TapeContactPenaltyWholeMarks(caseNo) = metrics.TapeContactPenaltyWholeMarks;
                RoadBoundaryViolation(caseNo) = metrics.RoadBoundaryViolation;
                RoadBoundaryViolationEvents(caseNo) = metrics.RoadBoundaryViolationEvents;
                TimeWithinRoad_pct(caseNo) = metrics.TimeWithinRoad_pct;
                MaxRoadBoundaryExcess_m(caseNo) = metrics.MaxRoadBoundaryExcess_m;
                MinBodyObstacleClearance_m(caseNo) = metrics.MinBodyObstacleClearance_m;
                MinWheelObstacleClearance_m(caseNo) = metrics.MinWheelObstacleClearance_m;
                MinCasterObstacleClearance_m(caseNo) = metrics.MinCasterObstacleClearance_m;
                MinObstacleClearance_m(caseNo) = metrics.MinObstacleClearance_m;
                CollisionComponent{caseNo} = metrics.CollisionComponent;
                Collision(caseNo) = metrics.Collision;
                CollisionEvents(caseNo) = metrics.CollisionEvents;
                MaxObstaclePenetration_m(caseNo) = metrics.MaxObstaclePenetration_m;
                CameraUpdateCount(caseNo) = metrics.CameraUpdateCount;
                CameraValidRate_pct(caseNo) = metrics.CameraValidRate_pct;
                UltrasonicUpdateCount(caseNo) = metrics.UltrasonicUpdateCount;
                UltrasonicReturnRate_pct(caseNo) = metrics.UltrasonicReturnRate_pct;
                CourseTaskPass(caseNo) = metrics.CourseTaskPass;
                CompletionTime_s(caseNo) = metrics.CompletionTime_s;
                SimulatedTime_s(caseNo) = time(end);
                WallClockTime_s(caseNo) = wallTime;
                MeanForwardSpeed_mps(caseNo) = metrics.MeanForwardSpeed_mps;
                RMSYawRateCommand_rps(caseNo) = metrics.RMSYawRateCommand_rps;
                Status{caseNo} = 'OK';

                runData{caseNo} = struct('time',time,'x',x,'xhat',xhat,'meas',meas, ...
                    'cmd',cmd,'ctl',ctl,'metrics',metrics);

                fprintf('    Success: %d | completed: %d | lane changes: %d | ', ...
                    metrics.Success, metrics.Completed, metrics.LaneChanges);
                fprintf('position RMSE: %.4f m | lane RMSE: %.4f m | wall: %.1f s\n', ...
                    metrics.RMSPositionError_m, metrics.RMSLaneCenterError_m, wallTime);

            catch ME
                Status{caseNo} = 'ERROR';
                ErrorMessage{caseNo} = ME.message;
                fprintf(2, '    ERROR: %s\n', ME.message);
            end
        end
    end
end

results = table(Task, Controller, Estimator, Success, CourseTaskPass, Completed, FaultStop, ...
    LaneChanges, RMSPositionError_m, MaxPositionError_m, ...
    RMSXEstimationError_m, RMSYEstimationError_m, RMSHeadingError_deg, ...
    RMSLaneCenterError_m, MaxLaneCenterError_m, ...
    LeftWheelTapeContactEvents, RightWheelTapeContactEvents, ...
    OuterTapeContactEvents, CentreTapeContactEvents, TapeContactPoints, ...
    TapeContactPenaltyEquivalent_marks, TapeContactPenaltyWholeMarks, ...
    OuterTapeTouches, CentreTapeCrossings, RoadBoundaryViolation, ...
    RoadBoundaryViolationEvents, TimeWithinRoad_pct, MaxRoadBoundaryExcess_m, ...
    MinBodyObstacleClearance_m, MinWheelObstacleClearance_m, ...
    MinCasterObstacleClearance_m, MinObstacleClearance_m, CollisionComponent, ...
    Collision, CollisionEvents, MaxObstaclePenetration_m, ...
    CameraUpdateCount, CameraValidRate_pct, UltrasonicUpdateCount, ...
    UltrasonicReturnRate_pct, CompletionTime_s, SimulatedTime_s, WallClockTime_s, ...
    MeanForwardSpeed_mps, RMSYawRateCommand_rps, Status, ErrorMessage);

% Diagnostic ordering per task: pass first, then fewer tape-contact points,
% lower lane-centre error, and shorter completion time. This is not a final mark.
RankWithinTask = nan(nCases,1);
for task = 1:2
    ids = find(Task == task & strcmp(Status,'OK'));
    if ~isempty(ids)
        subset = results(ids,:);
        subset = sortrows(subset, ...
            {'CourseTaskPass','TapeContactPoints','RMSLaneCenterError_m','CompletionTime_s'}, ...
            {'descend','ascend','ascend','ascend'});
        % Recover sorted original rows by matching controller/estimator labels.
        for q = 1:height(subset)
            original = find(Task == task & strcmp(Controller,subset.Controller{q}) & ...
                strcmp(Estimator,subset.Estimator{q}),1,'first');
            RankWithinTask(original) = q;
        end
    end
end
results.RankWithinTask = RankWithinTask;

% Create a sorted ranking table for convenient review.
ranking = results;
ranking = sortrows(ranking, {'Task','RankWithinTask'});

csvFile = fullfile(options.OutputFolder, 'comparison_results.csv');
matFile = fullfile(options.OutputFolder, 'comparison_results.mat');
plotFile = fullfile(options.OutputFolder, 'comparison_metrics.png');
scoreFile = fullfile(options.OutputFolder, 'course_score_report.csv');
reportFile = fullfile(options.OutputFolder, 'evaluation_report.md');
coursePlotFile = fullfile(options.OutputFolder, 'course_evaluation.png');
writetable(results, csvFile);
save(matFile, 'results', 'ranking', 'runData', 'options', '-v7.3');
write_course_evaluation_report(results,scoreFile,reportFile,coursePlotFile,options);

if options.ShowPlots
    make_comparison_plot(results, plotFile);
end

fprintf('\n============================================================\n');
fprintf('All combinations finished.\n');
fprintf('CSV: %s\nMAT: %s\n', csvFile, matFile);
fprintf('Course score report: %s\nEvaluation report: %s\n',scoreFile,reportFile);
if options.ShowPlots, fprintf('Course evaluation plot: %s\n',coursePlotFile); end
if options.ShowPlots
    fprintf('Plot: %s\n', plotFile);
end
fprintf('============================================================\n');
disp(ranking(:,{'Task','RankWithinTask','Controller','Estimator','CourseTaskPass', ...
    'TapeContactPoints','TapeContactPenaltyEquivalent_marks','RoadBoundaryViolation', ...
    'Collision','MinObstacleClearance_m','RMSLaneCenterError_m', ...
    'RMSPositionError_m','CompletionTime_s','Status'}));

end

function options = set_default(options, name, value)
if ~isfield(options,name) || isempty(options.(name))
    options.(name) = value;
end
end

function [exists, value] = get_base_variable(name)
exists = evalin('base', sprintf('exist(''%s'',''var'') ~= 0',name));
value = [];
if exists
    value = evalin('base',name);
end
end

function restore_base_variables(hadNoiseSeed,oldNoiseSeed,hadDisableView,oldDisableView, ...
                                  hadViewPause,oldViewPause)
if hadNoiseSeed
    assignin('base','noise_seed',oldNoiseSeed);
else
    evalin('base','clear noise_seed');
end
if hadDisableView
    assignin('base','AMR_DISABLE_LIVE_VIEW',oldDisableView);
else
    evalin('base','clear AMR_DISABLE_LIVE_VIEW');
end
if hadViewPause
    assignin('base','AMR_LIVE_VIEW_PAUSE_S',oldViewPause);
else
    evalin('base','clear AMR_LIVE_VIEW_PAUSE_S');
end
end

function modelFile = resolve_existing_model(modelName,requestedFile,runnerFolder)
% Resolve an existing model only. Deliberately contains no builder call.
modelFile = '';
if ~isempty(requestedFile)
    requestedFile = char(requestedFile);
    if exist(requestedFile,'file') ~= 2
        error('options.ModelFile does not exist: %s',requestedFile);
    end
    [~,baseName,ext] = fileparts(requestedFile);
    if ~strcmpi(ext,'.slx') || ~strcmp(baseName,modelName)
        error('ModelFile must be the existing %s.slx file.',modelName);
    end
    modelFile = requestedFile;
    return
end

% Prefer the already loaded model instance; caller may have opened it from
% a folder different from the comparison runner.
if bdIsLoaded(modelName)
    try
        modelFile = get_param(modelName,'FileName');
    catch
        modelFile = '';
    end
    return
end

candidates = { ...
    fullfile(runnerFolder,[modelName '.slx']), ...
    fullfile(pwd,[modelName '.slx'])};
whichFile = which([modelName '.slx']);
if ~isempty(whichFile)
    candidates{end+1} = whichFile; %#ok<AGROW>
end
for iCandidate = 1:numel(candidates)
    candidate = candidates{iCandidate};
    if ~isempty(candidate) && exist(candidate,'file') == 2
        modelFile = candidate;
        return
    end
end
end

function [data,time] = get_logged_signal(simOut,name,nColumns,Ts)
raw = [];
try
    raw = simOut.get(name);
catch
    try
        raw = evalin('base',name);
    catch
        error('Could not retrieve logged signal "%s" from the simulation output.',name);
    end
end

time = [];
if isa(raw,'timeseries')
    time = raw.Time(:);
    raw = raw.Data;
elseif isa(raw,'Simulink.SimulationData.Signal')
    vals = raw.Values;
    if isa(vals,'timeseries')
        time = vals.Time(:);
        raw = vals.Data;
    else
        raw = vals;
    end
elseif isstruct(raw) && isfield(raw,'signals')
    if isfield(raw,'time')
        time = raw.time(:);
    end
    raw = raw.signals.values;
end

if isa(raw,'timetable')
    time = seconds(raw.Properties.RowTimes - raw.Properties.RowTimes(1));
    raw = raw.Variables;
end
if ~isnumeric(raw)
    error('Logged signal "%s" has unsupported type %s.',name,class(raw));
end
raw = squeeze(raw);
if isvector(raw) && nColumns == 1
    raw = raw(:);
end
if size(raw,2) ~= nColumns && size(raw,1) == nColumns
    raw = raw.';
end

% Accommodate Array-format To Workspace data that may include time as col 1.
if size(raw,2) == nColumns+1
    candidateTime = raw(:,1);
    if all(isfinite(candidateTime)) && all(diff(candidateTime) >= -1e-10) ...
            && candidateTime(1) >= -1e-10
        if isempty(time)
            time = candidateTime;
        end
        raw = raw(:,2:end);
    end
end
if size(raw,2) ~= nColumns
    error('Logged signal "%s" has size %s; expected N-by-%d.', ...
        name, mat2str(size(raw)), nColumns);
end

data = double(raw);
if isempty(time)
    time = [];
else
    time = double(time(:));
end
if ~isempty(time) && numel(time) ~= size(data,1)
    time = [];
end
if isempty(time) && size(data,1) == 1
    time = 0;
end
if isempty(time) && Ts <= 0
    error('Invalid sample time while reconstructing time for %s.',name);
end
end

function time = get_simulation_time(simOut)
time = [];
try
    rawTime = simOut.get('tout');
    if isnumeric(rawTime)
        time = double(rawTime(:));
    end
catch
    try
        rawTime = simOut.tout;
        if isnumeric(rawTime)
            time = double(rawTime(:));
        end
    catch
        time = [];
    end
end
end

function make_comparison_plot(results,plotFile)
controllerNames = {'Pure Pursuit','Stanley','PID'};
estimatorNames = {'EKF','Markov'};
metricNames = {'RMSLaneCenterError_m','RMSPositionError_m','CompletionTime_s'};
yLabels = {'RMS lane-center error (m)','RMS pose-estimation error (m)','Completion time (s)'};
plotTitles = {'Tracking quality','Localization accuracy','Task completion'};

fig = figure('Name','AMR Controller and Estimator Comparison', ...
    'Color','w','Position',[80 80 1450 820]);
for task = 1:2
    for m = 1:3
        ax = subplot(2,3,(task-1)*3+m,'Parent',fig);
        values = nan(3,2);
        for c = 1:3
            for e = 1:2
                idx = find(results.Task==task & strcmp(results.Controller,controllerNames{c}) & ...
                    strcmp(results.Estimator,estimatorNames{e}),1,'first');
                if ~isempty(idx)
                    metricValues = results.(metricNames{m});
                    values(c,e) = metricValues(idx);
                end
            end
        end
        bar(ax,values);
        set(ax,'XTick',1:3,'XTickLabel',controllerNames);
        xtickangle(ax,25);
        ylabel(ax,yLabels{m});
        title(ax,sprintf('Task %d – %s',task,plotTitles{m}));
        grid(ax,'on');
        if task == 1 && m == 1
            legend(ax,estimatorNames,'Location','best');
        end
    end
end
if exist('sgtitle','file') || exist('sgtitle','builtin')
    sgtitle(fig,'All 12 Simulink configurations (same sensor-noise seed)');
end
saveas(fig,plotFile);
end
