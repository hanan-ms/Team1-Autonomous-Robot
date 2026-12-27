function [cmd, cn] = controller_step(c, xhat, meas, k, P, controller_select)

% controller_select: 1 = Pure Pursuit, 2 = Stanley, 3 = PID.
% c = [mode; v; w; x0; y0; y_target; integral; changes; aligned_count]

if nargin < 6
    controller_select = P.lateral;
end
if k == 0
    c = [0; 0; 0; 0; 0; P.lane_y; 0; 0; 0];
end
controller_select = max(1, min(3, round(controller_select)));
cn = c;
if mod(k, P.ctl_div) ~= 0
    cmd = c(2:3);
    return
end
dt = P.ctl_div*P.Ts;
X = xhat(1); Y = xhat(2); th = xhat(3);
mode = c(1); range = meas(10);
if mode == 0 && k >= P.calib_steps && meas(5) > 0.5
    mode = 1;
end
if (mode == 1 || mode == 2) && range <= P.estop
    mode = 4;
end
% Lane changes remain triggered by sensor range, not obstacle coordinates.
if mode == 1 && range <= P.trigger
    if c(8) < P.n_obs
        mode = 2;
        cn(4) = X; cn(5) = Y;
        if c(6) < 0
            cn(6) = 0.2;
        else
            cn(6) = -0.2;
        end
        cn(7) = 0; cn(9) = 0;
    else
        mode = 4;
    end
end
if mode == 2
    ok = X - cn(4) >= P.change_len - 0.02 && abs(Y - cn(6)) <= 0.03 ...
        && abs(th) <= 3*pi/180 && meas(5) > 0.5;
    if ok
        cn(9) = cn(9) + 1;
    else
        cn(9) = 0;
    end
    if cn(9) >= 3
        mode = 1;
        cn(8) = c(8) + 1;
        cn(7) = 0;
    elseif X - cn(4) > P.change_len + 0.75
        mode = 4;
    end
end
if X >= P.finish_x - 0.02 && (mode == 1 || mode == 2)
    mode = 3;
end
v = 0; w = 0;
if mode == 1 || mode == 2
    target = P.cruise;
    if mode == 2
        target = P.change_speed;
    elseif cn(8) < P.n_obs && range < P.us_none
        target = min(target, sqrt(P.change_speed^2 ...
            + 2*P.accel_cmd*max(0, range - P.trigger)));
    end
    target = min(target, sqrt(2*0.15*max(0, P.finish_x - X - 0.01)));
    step = P.accel_cmd*dt;
    v = c(2) + max(-step, min(step, target - c(2)));
    changing = mode == 2;
    switch controller_select
        case 1  % Pure Pursuit
            if changing, L = P.look_change; else, L = P.look_follow; end
            yr = path_ref(X + L, mode, cn, P);
            dx = L; dy = yr - Y;
            side = -sin(th)*dx + cos(th)*dy;
            w = 2*v*side/(dx^2 + dy^2);
        case 2  % Stanley converted to yaw rate
            xf = X + 0.15*cos(th); yf = Y + 0.15*sin(th);
            [yr, slope] = path_ref(xf, mode, cn, P);
            delta = atan(slope) - th + atan(P.k_stanley*(yr - yf)/(v + 0.2));
            w = v*tan(max(-1, min(1, delta)))/0.15;
        otherwise % PID with curvature feed-forward
            [yr, slope, curv] = path_ref(X, mode, cn, P);
            ey = yr - Y;
            cn(7) = max(-0.1, min(0.1, c(7) + ey*dt));
            w = v*curv + v*(P.pid(1)*ey + P.pid(2)*(atan(slope) - th) ...
                + P.pid(3)*cn(7));
    end
    if changing, lim = P.w_max_change; else, lim = P.w_max_follow; end
    lim = min(lim, max(0, (P.wheel_max - v)/(P.b/2)));
    w = max(-lim, min(lim, w));
end
cn(1) = mode; cn(2) = v; cn(3) = w;
cmd = [v; w];
end

function [y, slope, curv] = path_ref(x, mode, c, P)
% Lane centre or quintic S-curve from current lane to target lane.
y = c(6); slope = 0; curv = 0;
if mode == 2
    s = max(0, min(1, (x - c(4))/P.change_len));
    d = c(6) - c(5);
    y = c(5) + d*(10*s^3 - 15*s^4 + 6*s^5);
    slope = d*(30*s^2 - 60*s^3 + 30*s^4)/P.change_len;
    curv = d*(60*s - 180*s^2 + 120*s^3)/P.change_len^2/(1 + slope^2)^1.5;
end
end
