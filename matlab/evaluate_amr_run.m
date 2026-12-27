function metrics = evaluate_amr_run(x,xhat,meas,cmd,ctl,time,P,task)
%EVALUATE_AMR_RUN Course-aligned evaluation using the TRUE simulated pose.
%
% Inputs are logged Simulink signals:
%   x     N-by-8  true vehicle state
%   xhat  N-by-3  estimated [X Y theta]
%   meas  N-by-10 sensor vector (see sensors_step.m)
%   cmd   N-by-2  [linear velocity, yaw-rate] commands
%   ctl   N-by-9  controller state
%   time  N-by-1  simulation time
%   P     robot parameters from robot_params(task)
%   task  1 or 2
%
% Course interpretation used here:
%   - One point is counted each time an individual wheel enters contact with
%     an individual tape strip. A continuous contact episode counts once.
%   - The stated deduction equivalent is TapeContactPoints/3 marks. The course
%     brief does not specify rounding of partial groups, so both exact
%     equivalent and completed groups are reported.
%   - Task success requires completion, required lane changes, no collision,
%     and no excursion of the robot footprint beyond the outer road markings.
%     Tape-contact points are reported separately as a navigation-quality
%     penalty, not automatically treated as task failure.
%
% Collision checking includes chassis, both powered rear wheels and passive
% caster. P.wheel_x and P.wheel_length describe the current top-view geometry.

if nargin < 8
    error('evaluate_amr_run requires x, xhat, meas, cmd, ctl, time, P and task.');
end

% Normalize logged arrays to double and enforce a common sample count.
x = double(x); xhat = double(xhat); meas = double(meas);
cmd = double(cmd); ctl = double(ctl); time = double(time(:));
if size(x,2) < 8 || size(xhat,2) < 3 || size(meas,2) < 10 || ...
        size(cmd,2) < 2 || size(ctl,2) < 9
    error('Unexpected log dimensions. Expected x:8, xhat:3, meas:10, cmd:2, ctl:9 columns.');
end
n = min([size(x,1),size(xhat,1),size(meas,1),size(cmd,1),size(ctl,1),numel(time)]);
if n < 2
    error('At least two synchronized samples are required for evaluation.');
end
x = x(1:n,1:8); xhat = xhat(1:n,1:3); meas = meas(1:n,1:10);
cmd = cmd(1:n,1:2); ctl = ctl(1:n,1:9); time = time(1:n);

X = x(:,1); Y = x(:,2); theta = x(:,3); mode = round(ctl(:,1));
moving = x(:,4) > 0.01;
completed = any(mode == 3);
faultStop = any(mode == 4);
finished = completed && ~faultStop;
firstMoving = find(moving,1,'first');
firstFinished = find(mode == 3,1,'first');
if isempty(firstMoving) || isempty(firstFinished)
    completionTime = NaN;
else
    completionTime = time(firstFinished)-time(firstMoving);
end
laneChanges = round(ctl(end,8));

% Lane-centre tracking error during normal lane-following mode. This keeps
% the definition used by the existing comparison runner.
follow = moving & mode == 1;
if any(follow)
    latErr = Y(follow)-ctl(follow,6);
    rmsLane = sqrt(mean(latErr.^2));
    maxLane = max(abs(latErr));
else
    rmsLane = NaN; maxLane = NaN;
end

% Estimator error against ground truth. Heading residual is wrapped to [-pi,pi].
if any(moving)
    dxEst = xhat(moving,1)-X(moving);
    dyEst = xhat(moving,2)-Y(moving);
    dthEst = atan2(sin(xhat(moving,3)-theta(moving)), ...
                   cos(xhat(moving,3)-theta(moving)));
    rmsX = sqrt(mean(dxEst.^2));
    rmsY = sqrt(mean(dyEst.^2));
    rmsHeading = sqrt(mean(dthEst.^2))*180/pi;
    rmsPosition = sqrt(mean(dxEst.^2+dyEst.^2));
    maxPosition = max(hypot(dxEst,dyEst));
else
    rmsX=NaN; rmsY=NaN; rmsHeading=NaN; rmsPosition=NaN; maxPosition=NaN;
end

% Geometry values. These default to the geometry currently drawn by
% amr_live_view.m: wheel axle at local x=0 and wheel length 90 mm.
wheelX = get_parameter(P,'wheel_x',0.0);
wheelLength = get_parameter(P,'wheel_length',0.09);
wheelHalfLength = wheelLength/2;
wheelHalfWidth = P.tire_w/2;
bodyHalfLength = (P.body(2)-P.body(1))/2;
bodyCentreX = (P.body(2)+P.body(1))/2;

% Count every individual wheel/tape contact episode. The two wheels and each
% tape line are tracked separately so simultaneous contacts count separately.
nLines = P.n_lines;
leftTouch = false(n,nLines);
rightTouch = false(n,nLines);
for i = 1:n
    pose = [X(i) Y(i) theta(i)];
    wheelLeft = make_rect_world(wheelX,+P.wheel_y,wheelHalfLength, ...
        wheelHalfWidth,pose);
    wheelRight = make_rect_world(wheelX,-P.wheel_y,wheelHalfLength, ...
        wheelHalfWidth,pose);
    for j = 1:nLines
        tapeBox = [0 P.finish_x P.lines(j)-P.tape_w/2 P.lines(j)+P.tape_w/2];
        leftTouch(i,j) = polygon_aabb_signed_clearance(wheelLeft,tapeBox) <= 1e-10;
        rightTouch(i,j) = polygon_aabb_signed_clearance(wheelRight,tapeBox) <= 1e-10;
    end
end

isCentreLine = false(1,nLines);
for j = 1:nLines
    isCentreLine(j) = (task == 2) && abs(P.lines(j)) < 1e-10;
end
leftEventsByLine = zeros(1,nLines);
rightEventsByLine = zeros(1,nLines);
for j = 1:nLines
    leftEventsByLine(j) = count_contact_events(leftTouch(:,j));
    rightEventsByLine(j) = count_contact_events(rightTouch(:,j));
end
leftEvents = sum(leftEventsByLine);
rightEvents = sum(rightEventsByLine);
outerEvents = sum(leftEventsByLine(~isCentreLine))+sum(rightEventsByLine(~isCentreLine));
centreEvents = sum(leftEventsByLine(isCentreLine))+sum(rightEventsByLine(isCentreLine));
tapePoints = outerEvents+centreEvents;

% Road-boundary compliance: the complete footprint must remain between the
% outer tape centre-lines. Crossing the internal divider during a lane change
% is allowed; touching that tape is still reported as a tape-contact point.
roadMin = min(P.lines(1:nLines));
roadMax = max(P.lines(1:nLines));
outsideRoad = false(n,1);
maxRoadExcess = 0;
for i = 1:n
    pose = [X(i) Y(i) theta(i)];
    [fpMinY,fpMaxY] = footprint_y_extent(pose,P,wheelX,wheelHalfLength,wheelHalfWidth);
    lowExcess = max(0,roadMin-fpMinY);
    highExcess = max(0,fpMaxY-roadMax);
    excess = max(lowExcess,highExcess);
    outsideRoad(i) = excess > 1e-9;
    maxRoadExcess = max(maxRoadExcess,excess);
end
if any(moving)
    timeWithinRoad = 100*mean(~outsideRoad(moving));
    outsideMoving = outsideRoad & moving;
else
    timeWithinRoad = NaN;
    outsideMoving = outsideRoad;
end
roadBoundaryViolation = any(outsideMoving);
roadBoundaryEvents = count_contact_events(outsideMoving);

% Full-footprint obstacle clearance with substeps between logged poses to
% reduce the risk of missing a short collision between 10 ms samples.
minBody = NaN; minWheels = NaN; minCaster = NaN; minObstacle = NaN;
collisionComponent = 'none'; collision = false; collisionEvents = 0;
maxPenetration = 0;
if P.n_obs > 0
    minBody = inf; minWheels = inf; minCaster = inf; minObstacle = inf;
    collisionAtSample = false(n,1);
    substeps = max(1,round(get_parameter(P,'eval_collision_substeps',2)));
    for i = 1:n
        pose = [X(i) Y(i) theta(i)];
        [cb,cw,cc] = footprint_obstacle_clearances(pose,P,wheelX, ...
            wheelHalfLength,wheelHalfWidth,bodyCentreX,bodyHalfLength);
        [minBody,minWheels,minCaster,minObstacle,collisionComponent] = ...
            update_clearance_minima(cb,cw,cc,minBody,minWheels,minCaster, ...
                                    minObstacle,collisionComponent);
        collisionAtSample(i) = min([cb cw cc]) <= 0;

        if i < n
            dth = atan2(sin(theta(i+1)-theta(i)),cos(theta(i+1)-theta(i)));
            for q = 1:substeps
                a = q/(substeps+1);
                poseSub = [X(i)+a*(X(i+1)-X(i)), ...
                           Y(i)+a*(Y(i+1)-Y(i)), theta(i)+a*dth];
                [cb,cw,cc] = footprint_obstacle_clearances(poseSub,P,wheelX, ...
                    wheelHalfLength,wheelHalfWidth,bodyCentreX,bodyHalfLength);
                [minBody,minWheels,minCaster,minObstacle,collisionComponent] = ...
                    update_clearance_minima(cb,cw,cc,minBody,minWheels,minCaster, ...
                                            minObstacle,collisionComponent);
                if min([cb cw cc]) <= 0
                    collisionAtSample(i) = true;
                end
            end
        end
    end
    collision = minObstacle <= 0;
    collisionEvents = count_contact_events(collisionAtSample);
    maxPenetration = max(0,-minObstacle);
end

% Sensor-use diagnostics. Update flags identify new sensor samples; validity
% and return rates are conditional on those update instants.
camUpdates = meas(:,4) > 0.5;
camValidUpdates = camUpdates & (meas(:,5) > 0.5);
rngUpdates = meas(:,9) > 0.5;
rngReturns = rngUpdates & (meas(:,10) > P.us_min) & (meas(:,10) < P.us_none);
numCamUpdates = sum(camUpdates);
numRangeUpdates = sum(rngUpdates);
if numCamUpdates > 0
    cameraValidRate = 100*sum(camValidUpdates)/numCamUpdates;
else
    cameraValidRate = NaN;
end
if numRangeUpdates > 0
    ultrasonicReturnRate = 100*sum(rngReturns)/numRangeUpdates;
else
    ultrasonicReturnRate = NaN;
end

% Task success is distinct from tape-touch penalties. The brief treats tape
% contacts as navigation-quality points, while task completion/collision and
% staying inside the outer road are separate requirements.
coursePass = finished && laneChanges == P.n_obs && ~collision && ~roadBoundaryViolation;

metrics = struct();
metrics.Success = coursePass;
metrics.CourseTaskPass = coursePass;
metrics.Completed = completed;
metrics.FinishedWithoutFault = finished;
metrics.FaultStop = faultStop;
metrics.LaneChanges = laneChanges;
metrics.RMSPositionError_m = rmsPosition;
metrics.MaxPositionError_m = maxPosition;
metrics.RMSXEstimationError_m = rmsX;
metrics.RMSYEstimationError_m = rmsY;
metrics.RMSHeadingError_deg = rmsHeading;
metrics.RMSLaneCenterError_m = rmsLane;
metrics.MaxLaneCenterError_m = maxLane;
metrics.LeftWheelTapeContactEvents = leftEvents;
metrics.RightWheelTapeContactEvents = rightEvents;
metrics.OuterTapeContactEvents = outerEvents;
metrics.CentreTapeContactEvents = centreEvents;
metrics.TapeContactPoints = tapePoints;
metrics.TapeContactPenaltyEquivalent_marks = tapePoints/3;
metrics.TapeContactPenaltyWholeMarks = floor(tapePoints/3);
% Backward-compatible aliases retained for earlier analysis scripts.
metrics.OuterTapeTouches = outerEvents;
metrics.CentreTapeCrossings = centreEvents;
metrics.RoadBoundaryViolation = roadBoundaryViolation;
metrics.RoadBoundaryViolationEvents = roadBoundaryEvents;
metrics.TimeWithinRoad_pct = timeWithinRoad;
metrics.MaxRoadBoundaryExcess_m = maxRoadExcess;
metrics.MinBodyObstacleClearance_m = minBody;
metrics.MinWheelObstacleClearance_m = minWheels;
metrics.MinCasterObstacleClearance_m = minCaster;
metrics.MinObstacleClearance_m = minObstacle;
metrics.CollisionComponent = collisionComponent;
metrics.Collision = collision;
metrics.CollisionEvents = collisionEvents;
metrics.MaxObstaclePenetration_m = maxPenetration;
metrics.CompletionTime_s = completionTime;
if any(moving)
    metrics.MeanForwardSpeed_mps = mean((x(moving,5)+x(moving,6))/2);
    metrics.RMSYawRateCommand_rps = sqrt(mean(cmd(moving,2).^2));
else
    metrics.MeanForwardSpeed_mps = NaN;
    metrics.RMSYawRateCommand_rps = NaN;
end
metrics.CameraUpdateCount = numCamUpdates;
metrics.CameraValidRate_pct = cameraValidRate;
metrics.UltrasonicUpdateCount = numRangeUpdates;
metrics.UltrasonicReturnRate_pct = ultrasonicReturnRate;
end

function value = get_parameter(P,name,defaultValue)
if isfield(P,name) && ~isempty(P.(name))
    value = P.(name);
else
    value = defaultValue;
end
end

function poly = make_rect_world(cx,cy,halfLength,halfWidth,pose)
local = [-halfLength -halfWidth; halfLength -halfWidth; ...
          halfLength halfWidth; -halfLength halfWidth];
c = cos(pose(3)); s = sin(pose(3));
poly = [pose(1)+c*(cx+local(:,1))-s*(cy+local(:,2)), ...
        pose(2)+s*(cx+local(:,1))+c*(cy+local(:,2))];
end

function [minY,maxY] = footprint_y_extent(pose,P,wheelX,wheelHalfLength,wheelHalfWidth)
bodyCentreX = (P.body(1)+P.body(2))/2;
bodyHalfLength = (P.body(2)-P.body(1))/2;
body = make_rect_world(bodyCentreX,0,bodyHalfLength,P.body(3),pose);
wl = make_rect_world(wheelX,+P.wheel_y,wheelHalfLength,wheelHalfWidth,pose);
wr = make_rect_world(wheelX,-P.wheel_y,wheelHalfLength,wheelHalfWidth,pose);
c = cos(pose(3)); s = sin(pose(3));
casterY = pose(2)+s*P.caster_x;
allY = [body(:,2);wl(:,2);wr(:,2);casterY-P.caster_r;casterY+P.caster_r];
minY = min(allY); maxY = max(allY);
end

function [bodyClear,wheelClear,casterClear] = footprint_obstacle_clearances( ...
    pose,P,wheelX,wheelHalfLength,wheelHalfWidth,bodyCentreX,bodyHalfLength)
bodyPoly = make_rect_world(bodyCentreX,0,bodyHalfLength,P.body(3),pose);
wheelLeft = make_rect_world(wheelX,+P.wheel_y,wheelHalfLength,wheelHalfWidth,pose);
wheelRight = make_rect_world(wheelX,-P.wheel_y,wheelHalfLength,wheelHalfWidth,pose);
c = cos(pose(3)); s = sin(pose(3));
casterCentre = [pose(1)+c*P.caster_x, pose(2)+s*P.caster_x];
bodyClear = inf; wheelClear = inf; casterClear = inf;
for j = 1:P.n_obs
    obs = P.obs(j,:);
    bodyClear = min(bodyClear,polygon_aabb_signed_clearance(bodyPoly,obs));
    wheelClear = min(wheelClear,polygon_aabb_signed_clearance(wheelLeft,obs));
    wheelClear = min(wheelClear,polygon_aabb_signed_clearance(wheelRight,obs));
    casterClear = min(casterClear,circle_aabb_signed_clearance(casterCentre,P.caster_r,obs));
end
end

function [mb,mw,mc,mo,component] = update_clearance_minima(cb,cw,cc,mb,mw,mc,mo,component)
mb = min(mb,cb); mw = min(mw,cw); mc = min(mc,cc);
[localMin,which] = min([cb cw cc]);
if localMin < mo
    mo = localMin;
    names = {'chassis','wheels','caster'};
    component = names{which};
end
end

function d = circle_aabb_signed_clearance(center,radius,box)
dx = max([box(1)-center(1),0,center(1)-box(2)]);
dy = max([box(3)-center(2),0,center(2)-box(4)]);
if dx == 0 && dy == 0
    interiorDepth = min([center(1)-box(1),box(2)-center(1), ...
                         center(2)-box(3),box(4)-center(2)]);
    d = -(radius+interiorDepth);
else
    d = hypot(dx,dy)-radius;
end
end

function d = polygon_aabb_signed_clearance(poly,box)
% Signed polygon-to-AABB distance. Positive = separated, zero = touching,
% negative = overlap (minimum SAT penetration depth).
rect = [box(1) box(3); box(2) box(3); box(2) box(4); box(1) box(4)];
axes = [1 0;0 1];
polys = {poly,rect};
for p = 1:2
    q = polys{p};
    for k = 1:size(q,1)
        k2 = mod(k,size(q,1))+1;
        edge = q(k2,:)-q(k,:);
        axis = [-edge(2) edge(1)];
        normAxis = hypot(axis(1),axis(2));
        if normAxis > 0
            axes(end+1,:) = axis/normAxis; %#ok<AGROW>
        end
    end
end
minOverlap = inf;
separated = false;
for k = 1:size(axes,1)
    axis = axes(k,:);
    a = poly*axis(:); b = rect*axis(:);
    overlap = min(max(a),max(b))-max(min(a),min(b));
    if overlap < -1e-12
        separated = true;
        break;
    end
    minOverlap = min(minOverlap,overlap);
end
if ~separated
    d = -minOverlap;
    return;
end

% For separated convex polygons, closest points lie between a vertex and
% an edge. Check vertices of each polygon against all edges of the other.
d = inf;
for i = 1:size(poly,1)
    p = poly(i,:);
    for j = 1:4
        j2 = mod(j,4)+1;
        d = min(d,point_segment_distance(p,rect(j,:),rect(j2,:)));
    end
end
for i = 1:4
    p = rect(i,:);
    for j = 1:size(poly,1)
        j2 = mod(j,size(poly,1))+1;
        d = min(d,point_segment_distance(p,poly(j,:),poly(j2,:)));
    end
end
end

function d = point_segment_distance(p,a,b)
ab = b-a;
den = dot(ab,ab);
if den <= eps
    d = hypot(p(1)-a(1),p(2)-a(2));
else
    t = dot(p-a,ab)/den;
    t = max(0,min(1,t));
    q = a+t*ab;
    d = hypot(p(1)-q(1),p(2)-q(2));
end
end

function count = count_contact_events(mask)
mask = logical(mask(:));
if isempty(mask)
    count = 0;
else
    count = sum(mask & ~[false;mask(1:end-1)]);
end
end
