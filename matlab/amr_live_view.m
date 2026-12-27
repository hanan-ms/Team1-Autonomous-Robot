function amr_live_view(x,xhat,meas,ctl,task,beliefXY,estimatorSelect,controllerSelect,t)
% Batch-comparison runs set this base-workspace flag to avoid opening a
% separate animation window for each of the 12 combinations.
try
    disableView = evalin('base','AMR_DISABLE_LIVE_VIEW');
    if ~isempty(disableView) && logical(disableView)
        return;
    end
catch
    % Flag is absent during an ordinary interactive Simulink run.
end
%AMR_LIVE_VIEW Live 2D AMR dashboard called from the Simulink model.
% This is a normal MATLAB graphics function invoked through coder.extrinsic
% by the LiveVisualizer MATLAB Function block. Run the model in Normal mode.

persistent fig axRoad axBelief hBody hWheelL hWheelR hCaster hHeading ...
    hRange hTruePath hEstPath hEstMarker hBeliefImg hBeliefMarker ...
    hRoadTitle trueX trueY estX estY lastTask lastN

P = robot_params(round(task));
k = round(t/P.Ts);

% Refresh every P.vis_div base steps, while creating the window on first call.
needCreate = isempty(fig) || ~ishandle(fig) || isempty(lastTask) || lastTask ~= round(task);
if needCreate
    if ~isempty(fig) && ishandle(fig)
        close(fig);
    end
    fig = figure('Name','MCT443s AMR - Live Simulink Visualization', ...
        'NumberTitle','off','Color','w','Position',[80 80 1450 680]);
    clf(fig);
    axRoad = subplot(1,2,1,'Parent',fig);
    axBelief = subplot(1,2,2,'Parent',fig);
    hold(axRoad,'on'); grid(axRoad,'on'); axis(axRoad,'equal');
    xlim(axRoad,[-0.35 10.5]);
    if task == 1
        ylim(axRoad,[-0.34 0.34]);
    else
        ylim(axRoad,[-0.50 0.50]);
    end
    xlabel(axRoad,'X (m)'); ylabel(axRoad,'Y (m)');
    title(axRoad,'Robot motion and lane tracking');

    % Tape/road boundaries.
    for q = 1:P.n_lines
        plot(axRoad,[0 P.finish_x],[P.lines(q) P.lines(q)], ...
            'k-','LineWidth',2.2,'HandleVisibility','off');
    end
    if task == 1
        plot(axRoad,[0 P.finish_x],[0 0],'k:','LineWidth',1.0,'HandleVisibility','off');
    else
        plot(axRoad,[0 P.finish_x],[-0.2 -0.2],'k:','LineWidth',0.8,'HandleVisibility','off');
        plot(axRoad,[0 P.finish_x],[0.2 0.2],'k:','LineWidth',0.8,'HandleVisibility','off');
    end

    % Fixed obstacles from the simulated world map.
    for q = 1:P.n_obs
        o = P.obs(q,:);
        patch(axRoad,o([1 2 2 1]),o([3 3 4 4]),[0.82 0.53 0.27], ...
            'EdgeColor',[0.25 0.18 0.12],'LineWidth',1.2);
    end

    hTruePath = plot(axRoad,nan,nan,'b-','LineWidth',1.5,'DisplayName','True path');
    hEstPath = plot(axRoad,nan,nan,'r--','LineWidth',1.2,'DisplayName','Estimated path');
    hBody = patch(axRoad,nan,nan,[0.15 0.48 0.88], ...
        'EdgeColor',[0.05 0.15 0.35],'LineWidth',1.5,'DisplayName','Robot body');
    hWheelL = patch(axRoad,nan,nan,[0.12 0.12 0.12],'EdgeColor','k');
    hWheelR = patch(axRoad,nan,nan,[0.12 0.12 0.12],'EdgeColor','k');
    hCaster = plot(axRoad,nan,nan,'ko','MarkerFaceColor',[0.25 0.25 0.25], ...
        'MarkerSize',7,'DisplayName','Passive caster');
    hHeading = plot(axRoad,nan,nan,'b-','LineWidth',2.0,'DisplayName','Heading');
    hRange = plot(axRoad,nan,nan,'m-','LineWidth',1.4,'DisplayName','Range ray');
    hEstMarker = plot(axRoad,nan,nan,'ro','MarkerFaceColor','r','MarkerSize',5, ...
        'DisplayName','Estimated pose');
    legend(axRoad,'Location','southoutside','NumColumns',3);

    % Markov belief heatmap (marginalized over heading).
    hold(axBelief,'on');
    initialBelief = zeros(P.loc_ny,P.loc_nx);
    hBeliefImg = imagesc(axBelief,[P.loc_x_min P.loc_x_max], ...
        [P.loc_y_min P.loc_y_max],initialBelief);
    set(axBelief,'YDir','normal');
    colormap(axBelief,parula(128));
    colorbar(axBelief);
    hBeliefMarker = plot(axBelief,nan,nan,'r+','MarkerSize',12,'LineWidth',2);
    xlim(axBelief,[P.loc_x_min P.loc_x_max]);
    ylim(axBelief,[P.loc_y_min P.loc_y_max]);
    xlabel(axBelief,'X (m)'); ylabel(axBelief,'Y (m)');
    title(axBelief,'Markov belief P(X,Y), marginalized over heading');
    hRoadTitle = title(axRoad,sprintf('Task %d | waiting for simulation',round(task)));

    trueX = zeros(0,1); trueY = zeros(0,1);
    estX = zeros(0,1); estY = zeros(0,1);
    lastTask = round(task);
    lastN = 0;
end

if k == 0
    trueX = zeros(0,1); trueY = zeros(0,1);
    estX = zeros(0,1); estY = zeros(0,1);
end
if mod(k,P.vis_div) ~= 0 && k ~= 0
    return
end

% Unit Delay signals start at zero. Show the selected task's true spawn pose
% from the first frame, before the first delayed state update is available.
xPlot = x;
if k == 0
    xPlot(1:3) = P.start;
end

% Accumulate sampled paths (bounded to avoid unbounded figure memory).
trueX(end+1,1) = xPlot(1); %#ok<AGROW>
trueY(end+1,1) = xPlot(2); %#ok<AGROW>
estX(end+1,1) = xhat(1); %#ok<AGROW>
estY(end+1,1) = xhat(2); %#ok<AGROW>
if numel(trueX) > 5000
    trueX = trueX(end-3999:end); trueY = trueY(end-3999:end);
    estX = estX(end-3999:end); estY = estY(end-3999:end);
end
set(hTruePath,'XData',trueX,'YData',trueY);
set(hEstPath,'XData',estX,'YData',estY);
set(hEstMarker,'XData',xhat(1),'YData',xhat(2));

% Transform robot footprint from local body coordinates into world frame.
th = xPlot(3); cth = cos(th); sth = sin(th);
localX = [P.body(1) P.body(2) P.body(2) P.body(1)];
localY = [-P.body(3) -P.body(3) P.body(3) P.body(3)];
[gx,gy] = local_to_world(localX,localY,xPlot(1),xPlot(2),cth,sth);
set(hBody,'XData',gx,'YData',gy);

% Powered rear wheels, offset laterally from the axle centre.
wheelLocalX = [-0.045 0.045 0.045 -0.045];
wheelLocalY = [-P.tire_w/2 -P.tire_w/2 P.tire_w/2 P.tire_w/2];
[wx,wy] = local_to_world(wheelLocalX,wheelLocalY-P.wheel_y, ...
    xPlot(1),xPlot(2),cth,sth);
set(hWheelL,'XData',wx,'YData',wy);
[wx,wy] = local_to_world(wheelLocalX,wheelLocalY+P.wheel_y, ...
    xPlot(1),xPlot(2),cth,sth);
set(hWheelR,'XData',wx,'YData',wy);

% Passive front caster shown as a small circle (swivel mechanics are not modeled).
ang = linspace(0,2*pi,24);
[cx,cy] = local_to_world(P.caster_x+P.caster_r*cos(ang), ...
    P.caster_r*sin(ang),xPlot(1),xPlot(2),cth,sth);
set(hCaster,'XData',cx,'YData',cy);

% Robot forward heading marker.
frontX = xPlot(1)+0.30*cos(th);
frontY = xPlot(2)+0.30*sin(th);
set(hHeading,'XData',[xPlot(1) frontX],'YData',[xPlot(2) frontY]);

% Ultrasonic range ray (displayed only for a finite return).
r = meas(10);
sx = xPlot(1)+P.us_x*cos(th)-P.us_y*sin(th);
sy = xPlot(2)+P.us_x*sin(th)+P.us_y*cos(th);
if r > P.us_min && r < P.us_max
    ex = sx+r*cos(th); ey = sy+r*sin(th);
    set(hRange,'XData',[sx ex],'YData',[sy ey]);
else
    set(hRange,'XData',nan,'YData',nan);
end

% Update the 2-D Markov belief heatmap. If EKF is selected, show zeros and
% make the estimator selection explicit in the title.
if numel(beliefXY) == P.loc_nx*P.loc_ny && estimatorSelect >= 1.5
    Bxy = reshape(beliefXY,P.loc_nx,P.loc_ny)';
    set(hBeliefImg,'CData',Bxy);
    title(axBelief,'Markov belief P(X,Y), marginalized over heading');
else
    set(hBeliefImg,'CData',zeros(P.loc_ny,P.loc_nx));
    title(axBelief,'Markov belief disabled (EstimatorSelect = 1: EKF)');
end
set(hBeliefMarker,'XData',xhat(1),'YData',xhat(2));

% Human-readable status.
mode = round(ctl(1));
modeNames = {'Waiting','Following','Lane change','Finished','Fault stop'};
if mode >= 0 && mode <= 4
    modeText = modeNames{mode+1};
else
    modeText = 'Unknown';
end
controllerNames = {'Pure Pursuit','Stanley','PID'};
ci = max(1,min(3,round(controllerSelect)));
if estimatorSelect >= 1.5, estimatorName = 'Markov'; else, estimatorName = 'EKF'; end
set(hRoadTitle,'String',sprintf('Task %d | %s | %s | %s | t = %.2f s | v = %.2f m/s | range = %.2f m', ...
    round(task),modeText,controllerNames{ci},estimatorName,t,mean(xPlot(5:6)),r));

drawnow limitrate;
end

function [gx,gy] = local_to_world(lx,ly,x,y,c,s)
gx = x+c*lx-s*ly;
gy = y+s*lx+c*ly;
end
