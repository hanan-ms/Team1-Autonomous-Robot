function P = robot_params(task)
%ROBOT_PARAMS Parameters for the unified MCT443s AMR Simulink model.
% task = 1: single-lane following; task = 2: two-lane obstacle avoidance.
% All dimensions are SI units and angles are radians.
%#codegen
P.task = task;
P.Ts = 0.01;
P.cam_div = 5;
P.rng_div = 10;
P.ctl_div = 5;
P.calib_steps = 200;

% Differential-drive platform (two powered rear wheels + passive caster).
r_wheel = 0.0325;
wheel_max = 26.17993878*r_wheel;
P.r = r_wheel;
P.b = 0.23;
P.wheel_max = wheel_max;
P.acc_max = 0.25;
P.tau = 0.08;
P.gain_l = 1.0;
P.gain_r = 0.99;
P.tire_w = 0.028;
P.wheel_y = 0.115;
P.body = [-0.066 0.223 0.139];
P.caster_x = 0.126;
P.caster_r = 0.01875;

% Encoders and IMU (ASSUMED values to be calibrated on hardware).
P.cpr = 1503;
P.gyro_bias = 0.01;
P.gyro_std = 0.005;

% Camera geometry.
P.img_w = 640;
P.fx = 320/tan(0.9337511498169663/2);
P.cx = 320;
P.cy = 240;
P.scan_row = 396;
P.cam_x = 0.1451503662;
P.cam_y = 0.00004981513819;
P.cam_z = 0.03250000182 + 0.1682139286;
P.cam_pitch = -0.08854607145;
P.base_pitch = -0.00420084;
P.tape_z = 0.002;
P.tape_w = 0.02;
P.cam_std = 1.5;

% Ultrasonic sensor geometry and range limits.
P.us_x = 0.2123;
P.us_y = 0.0001;
P.us_beams = linspace(-0.1308997, 0.1308997, 9);
P.us_min = 0.02;
P.us_max = 4.0;
P.us_none = 5.0;
P.us_std = 0.01;

% Task-specific road and known simulated-world map.
if task == 1
    P.n_lines = 2;
    P.lines = [0.2 -0.2 0];
    P.n_obs = 0;
    P.start = [0; 0; 0];
    P.lane_y = 0;
else
    P.n_lines = 3;
    P.lines = [0.4 0 -0.4];
    P.n_obs = 2;
    P.start = [0; -0.17; 0];
    P.lane_y = -0.2;
end
% Known to the simulated sensor/localizer, not exposed to the controller.
P.obs = [3.875 4.125 -0.32 -0.08; 7.875 8.125 0.08 0.32];

% Common controller settings. Controller selection is a Simulink input:
% 1 = Pure Pursuit, 2 = Stanley, 3 = PID.
P.lateral = 1;
P.cruise = 0.8;
P.change_speed = 0.75;
P.accel_cmd = 0.2;
P.finish_x = 10.1;
P.trigger = 1.5;
P.estop = 0.8;
P.change_len = 1.6;
P.look_follow = 0.5;
P.look_change = 0.3;
P.k_stanley = 1.5;
P.pid = [6.0 2.5 0.5];
P.w_max_follow = 0.25;
P.w_max_change = 0.8;

% EKF parameters.
P.q_xy = 0.01/sqrt(0.10);
P.q_th = (pi/180)/sqrt(0.10);
P.r_px = 3.0;
P.P0 = diag([0.10 0.05 5*pi/180].^2);

% 2-D display grid for the particle belief heatmap (not the estimator state).
P.loc_x_min = -0.2;
P.loc_x_max = 10.2;
P.loc_dx = 0.2;
loc_nx = 53;
P.loc_nx = loc_nx;
P.loc_y_min = -0.4;
P.loc_y_max = 0.4;
P.loc_dy = 0.04;
loc_ny = 21;
P.loc_ny = loc_ny;
P.loc_div = 5;                  % update at 20 Hz, not 100 Hz
P.loc_init_sigma = [0.10 0.05 5*pi/180];
P.loc_r_px = 3.0;
P.loc_r_range = 0.06;           % robust range likelihood std (m)
% Particle-based Markov / Monte Carlo Localization settings.
loc_particle_count = 1200;
P.loc_particle_count = loc_particle_count;
P.loc_motion_sigma_s = 0.0015;  % metres per localization update
P.loc_motion_sigma_th = 0.0015;% radians per localization update
P.loc_resample_sigma_xy = 0.0015;
P.loc_resample_sigma_th = 0.002; % radians
P.loc_ess_ratio = 0.55;
P.loc_cluster_radius = 0.35;   % dominant-mode extraction radius (m)
P.loc_cluster_heading = 25*pi/180;
P.vis_div = 5;                  % refresh live display at 20 Hz
end
