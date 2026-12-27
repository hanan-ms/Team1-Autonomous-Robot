function write_course_evaluation_report(results,scoreFile,reportFile,coursePlotFile,options)
%WRITE_COURSE_EVALUATION_REPORT Write course-aligned AMR evaluation outputs.
%
% This helper reports the metrics already calculated by evaluate_amr_run.
% It does not invent an overall course mark. Tape-contact deductions are
% reported as TapeContactPoints/3, because the brief states that 3 points
% correspond to a 1-mark navigation-quality penalty but does not specify
% how partial groups are rounded.

if nargin < 5 || isempty(options)
    options = struct();
end

required = {'Task','Controller','Estimator','Status','CourseTaskPass', ...
    'Completed','FaultStop','LaneChanges','CompletionTime_s', ...
    'TapeContactPoints','TapeContactPenaltyEquivalent_marks', ...
    'TapeContactPenaltyWholeMarks','RMSLaneCenterError_m', ...
    'RMSPositionError_m','RMSHeadingError_deg','RoadBoundaryViolation', ...
    'Collision','CollisionEvents','MinObstacleClearance_m'};
missing = required(~ismember(required,results.Properties.VariableNames));
if ~isempty(missing)
    error('write_course_evaluation_report:MissingColumns', ...
        'Results table is missing required column(s): %s',strjoin(missing,', '));
end

% Compact course-oriented CSV: retain status/error information so failed
% evaluations can never be mistaken for valid zero-valued metrics.
scoreFields = {'Task','Controller','Estimator','Status','ErrorMessage', ...
    'CourseTaskPass','Completed','FaultStop','LaneChanges','CompletionTime_s', ...
    'TapeContactPoints','TapeContactPenaltyEquivalent_marks', ...
    'TapeContactPenaltyWholeMarks','RoadBoundaryViolation', ...
    'RoadBoundaryViolationEvents','TimeWithinRoad_pct', ...
    'Collision','CollisionEvents','CollisionComponent', ...
    'MinBodyObstacleClearance_m','MinWheelObstacleClearance_m', ...
    'MinCasterObstacleClearance_m','MinObstacleClearance_m', ...
    'RMSLaneCenterError_m','MaxLaneCenterError_m', ...
    'RMSPositionError_m','MaxPositionError_m','RMSHeadingError_deg'};
scoreFields = scoreFields(ismember(scoreFields,results.Properties.VariableNames));
writetable(results(:,scoreFields),scoreFile);

% Human-readable report.
fid = fopen(reportFile,'w');
if fid < 0
    error('write_course_evaluation_report:FileOpen', ...
        'Could not create evaluation report: %s',reportFile);
end
closer = onCleanup(@() fclose(fid)); %#ok<NASGU>

modelName = 'autonomous_amr';
if isfield(options,'ModelName') && ~isempty(options.ModelName)
    modelName = char(options.ModelName);
end
noiseSeedText = 'not specified';
if isfield(options,'NoiseSeed') && ~isempty(options.NoiseSeed)
    noiseSeedText = num2str(options.NoiseSeed);
end
stopTimeText = 'not specified';
if isfield(options,'StopTime') && ~isempty(options.StopTime)
    stopTimeText = char(string(options.StopTime));
end

fprintf(fid,'# AMR controller and estimator evaluation\n\n');
fprintf(fid,'- Simulink model: `%s`\n',modelName);
fprintf(fid,'- Sensor-noise seed: `%s` (shared by all configurations)\n',noiseSeedText);
fprintf(fid,'- Stop time: `%s s`\n',stopTimeText);
fprintf(fid,'- Configurations in table: %d\n\n',height(results));
fprintf(fid,'## Evaluation interpretation\n\n');
fprintf(fid,['A run is marked as a course-pass by the evaluator when it reaches ' ...
    'the completed state, performs the required number of lane changes, has ' ...
    'no detected collision, and does not violate the outer road boundary. ' ...
    'Tape contacts are reported separately as navigation-quality penalties.\n\n']);
fprintf(fid,['The tape penalty equivalent is `TapeContactPoints / 3` marks. ' ...
    'The whole-mark column counts only complete groups of three points. ' ...
    'The project brief does not specify rounding of partial groups, so no ' ...
    'additional rounding rule is assumed here.\n\n']);
fprintf(fid,['This file summarizes one simulation per Task/Controller/Estimator ' ...
    'combination. It is not an official course mark or a substitute for the ' ...
    'required physical runs.\n\n']);

for task = 1:2
    taskRows = results(results.Task == task,:);
    valid = strcmp(taskRows.Status,'OK');
    validRows = taskRows(valid,:);
    passRows = validRows(validRows.CourseTaskPass,:);

    fprintf(fid,'## Task %d\n\n',task);
    fprintf(fid,'- Evaluated configurations: %d/%d\n',height(validRows),height(taskRows));
    fprintf(fid,'- Course-pass configurations: %d\n',height(passRows));
    fprintf(fid,'- Collision cases: %d\n',sum(validRows.Collision));
    fprintf(fid,'- Outer-road-boundary violations: %d\n\n',sum(validRows.RoadBoundaryViolation));

    if ~isempty(passRows)
        timedPass = passRows(isfinite(passRows.CompletionTime_s),:);
        if ~isempty(timedPass)
            timedPass = sortrows(timedPass,{'CompletionTime_s','TapeContactPoints'});
            best = timedPass(1,:);
            fprintf(fid,'Best passing completion time: **%.3f s** (%s + %s).\n\n', ...
                best.CompletionTime_s(1),best.Controller{1},best.Estimator{1});
        else
            fprintf(fid,'Passing configuration(s) found, but completion time was unavailable.\n\n');
        end
    else
        fprintf(fid,'No configuration passed all evaluator checks.\n\n');
    end

    fprintf(fid,'| Controller | Estimator | Status | Course pass | Lane changes | Tape points | Penalty equivalent (marks) | Lane RMSE (m) | Completion (s) |\n');
    fprintf(fid,'|---|---|---:|---:|---:|---:|---:|---:|---:|\n');
    for q = 1:height(taskRows)
        row = taskRows(q,:);
        passText = 'N/A';
        if strcmp(row.Status{1},'OK')
            passText = yes_no(row.CourseTaskPass(1));
        end
        fprintf(fid,'| %s | %s | %s | %s | %s | %s | %s | %s | %s |\n', ...
            row.Controller{1},row.Estimator{1},row.Status{1},passText, ...
            fmt_num(row.LaneChanges(1),'%.0f'), ...
            fmt_num(row.TapeContactPoints(1),'%.0f'), ...
            fmt_num(row.TapeContactPenaltyEquivalent_marks(1),'%.3f'), ...
            fmt_num(row.RMSLaneCenterError_m(1),'%.4f'), ...
            fmt_num(row.CompletionTime_s(1),'%.3f'));
    end
    fprintf(fid,'\n');
end
fprintf(fid,'\nSimulation data only; no physical-robot performance is inferred.\n');

% Course-oriented plot: tape points for each controller/estimator pair.
% Failed evaluations are NaN (not zero), avoiding a false perfect score.
if isfield(options,'ShowPlots') && options.ShowPlots && ...
        ~isempty(coursePlotFile)
    try
        fig = figure('Visible','off','Color','w', ...
            'Name','AMR course evaluation','Position',[100 100 1250 650]);
        for task = 1:2
            ax = subplot(1,2,task,'Parent',fig);
            ids = find(results.Task == task);
            vals = nan(numel(ids),1);
            labels = cell(numel(ids),1);
            for q = 1:numel(ids)
                k = ids(q);
                if strcmp(results.Status{k},'OK')
                    vals(q) = results.TapeContactPoints(k);
                    if results.CourseTaskPass(k)
                        tag = 'PASS';
                    else
                        tag = 'FAIL';
                    end
                else
                    tag = 'NOT EVALUATED';
                end
                labels{q} = sprintf('%s | %s | %s', ...
                    results.Controller{k},results.Estimator{k},tag);
            end
            bar(ax,vals);
            set(ax,'XTick',1:numel(ids),'XTickLabel',labels);
            xtickangle(ax,35);
            ylabel(ax,'Tape-contact points');
            title(ax,sprintf('Task %d: tape-contact penalty',task));
            grid(ax,'on');
        end
        if exist('sgtitle','file') || exist('sgtitle','builtin')
            sgtitle(fig,'Navigation-quality penalty: every 3 tape points = 1 mark');
        end
        saveas(fig,coursePlotFile);
        close(fig);
    catch plotError
        if exist('fig','var') && isgraphics(fig)
            close(fig);
        end
        warning('Could not create course evaluation plot: %s',plotError.message);
    end
end
end

function s = yes_no(value)
if value, s = 'YES'; else, s = 'NO'; end
end

function s = fmt_num(value,formatSpec)
if isempty(value) || ~isfinite(value)
    s = 'N/A';
else
    s = sprintf(formatSpec,value);
end
end
