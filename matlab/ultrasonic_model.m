function d = ultrasonic_model(x, y, th, P)
% ULTRASONIC_MODEL Nearest ray/box hit over the sensor cone (range_model.py).
sx = x + P.us_x*cos(th) - P.us_y*sin(th);
sy = y + P.us_x*sin(th) + P.us_y*cos(th);
d = P.us_none;
for k = 1:P.n_obs
    box = P.obs(k,:);
    for j = 1:numel(P.us_beams)
        dx = cos(th + P.us_beams(j));
        dy = sin(th + P.us_beams(j));
        [nx, fx] = slab(sx, dx, box(1), box(2));
        [ny, fy] = slab(sy, dy, box(3), box(4));
        enter = max(nx, ny);
        if enter <= min(fx, fy) && enter >= P.us_min && enter <= P.us_max
            d = min(d, enter);
        end
    end
end
end

function [n, f] = slab(o, d, lo, hi)
if abs(d) < 1e-12
    if o >= lo && o <= hi
        n = -inf; f = inf;
    else
        n = inf; f = -inf;
    end
else
    a = (lo - o)/d; b = (hi - o)/d;
    n = min(a, b); f = max(a, b);
end
end
