function [meas, sn] = sensors_step(x, s, noise, k, P)
%SENSORS_STEP Simulated gyro, encoders, camera and ultrasonic.
% noise = 5 unit-normal samples [gyro; line1; line2; line3; range]
% s     = held camera/range data [cam_valid; px1; px2; px3; range]
% meas  = [gyro; ticksL; ticksR; cam_new; cam_valid; px1; px2; px3;
%          range_new; range]
sn = s;
gyro = (x(6) - x(5))/P.b + P.gyro_bias + P.gyro_std*noise(1);
ticks = floor(x(7:8)*P.cpr/(2*pi));
cam_new = mod(k, P.cam_div) == 0;
if cam_new
    u = project_lines(x(2), x(3), P);
    row = 200*ones(P.img_w,1);            % bright floor
    for i = 1:P.n_lines
        half = P.fx*P.tape_w/2/1.31/cos(x(3));
        c = u(i) + P.cam_std*noise(1+i);
        lo = max(1, round(c - half) + 1);
        hi = min(P.img_w, round(c + half) + 1);
        for j = lo:hi
            row(j) = 20;                  % black tape
        end
    end
    [valid, px] = lane_detect(row, P);
    sn(1) = double(valid);
    sn(2:4) = px;
end
rng_new = mod(k, P.rng_div) == 0;
if rng_new
    d = ultrasonic_model(x(1), x(2), x(3), P);
    if d < P.us_none
        d = max(P.us_min, d + P.us_std*noise(5));
    end
    sn(5) = d;
end
meas = [gyro; ticks; double(cam_new); sn(1); sn(2:4); double(rng_new); sn(5)];
end
