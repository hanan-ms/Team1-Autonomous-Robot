function [xhat, en] = estimator_step(e, meas, k, P, active)
%ESTIMATOR_STEP EKF baseline: encoder + gyro prediction, camera correction.
% State: [X;Y;theta;C(:);bias_sum;bias_count;last_ticksL;last_ticksR]
% The state is initialized from P.start at k==0

if nargin < 5
    active = true;
end
if ~active
    en = e;
    xhat = e(1:3);
    return
end
if k == 0
    e = [P.start; P.P0(:); 0; 0; 0; 0];
end
en = e;
x = e(1:3);
C = reshape(e(4:12), 3, 3);
if k < P.calib_steps
    en(13) = e(13) + meas(1);
    en(14) = e(14) + 1;
else
    bias = e(13)/max(1, e(14));
    ds = sum(meas(2:3) - e(15:16))/2*(2*pi*P.r/P.cpr);
    dth = (meas(1) - bias)*P.Ts;
    mid = x(3) + dth/2;
    F = [1 0 -ds*sin(mid); 0 1 ds*cos(mid); 0 0 1];
    x = x + [ds*cos(mid); ds*sin(mid); dth];
    q = abs(ds) + abs(dth);
    C = F*C*F' + diag([P.q_xy^2 P.q_xy^2 P.q_th^2])*q;
end
if meas(4) > 0.5 && meas(5) > 0.5
    % Tape lines constrain lateral position and heading, not longitudinal X.
    for i = 1:P.n_lines
        u = project_lines(x(2), x(3), P);
        du = project_lines(x(2) + 1e-5, x(3), P);
        dt = project_lines(x(2), x(3) + 1e-5, P);
        H = [0, (du(i) - u(i))/1e-5, (dt(i) - u(i))/1e-5];
        S = H*C*H' + P.r_px^2;
        nu = meas(5+i) - u(i);
        if nu^2 < 25*S
            K = C*H'/S;
            x = x + K*nu;
            C = (eye(3) - K*H)*C;
            C = (C + C')/2;
        end
    end
end
en(1:3) = x;
en(4:12) = C(:);
en(15:16) = meas(2:3);
xhat = x;
end
