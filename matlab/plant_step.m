function xn = plant_step(x, cmd, P)

% x = [X; Y; theta; v_ref; v_left; v_right; angle_left; angle_right]
Ts = P.Ts;
dv = P.acc_max*Ts;
vref = x(4) + max(-dv, min(dv, cmd(1) - x(4)));
w = cmd(2);
ul = max(-P.wheel_max, min(P.wheel_max, vref - w*P.b/2))*P.gain_l;
ur = max(-P.wheel_max, min(P.wheel_max, vref + w*P.b/2))*P.gain_r;
a = 1 - exp(-Ts/P.tau);
vl = x(5) + a*(ul - x(5));
vr = x(6) + a*(ur - x(6));
v = (vl + vr)/2;
om = (vr - vl)/P.b;
th = x(3) + om*Ts/2;
xn = [x(1) + v*cos(th)*Ts
      x(2) + v*sin(th)*Ts
      x(3) + om*Ts
      vref; vl; vr
      x(7) + vl*Ts/P.r
      x(8) + vr*Ts/P.r];
end

