function [xhat, en, beliefXY] = markov_estimator_step(e, meas, k, P, active)
% MARKOV_ESTIMATOR_STEP Particle-based Markov localization (Monte Carlo Localization).

N = P.loc_particle_count;
particleLength = 3*N;
weightStart = particleLength + 1;
scalarStart = 4*N + 1;

xhat = P.start;
en = e;
beliefXY = zeros(P.loc_nx*P.loc_ny,1);

if ~active
    return
end

particles = reshape(e(1:particleLength),3,N);
weights = e(weightStart:weightStart+N-1);

% Initialize a deterministic, repeatable Gaussian particle cloud at P.start.
if k == 0 || sum(weights) < 1e-12
    for i = 1:N
        zx = normal_sample(i,0,1);
        zy = normal_sample(i,0,2);
        zt = normal_sample(i,0,3);
        particles(1,i) = P.start(1) + P.loc_init_sigma(1)*zx;
        particles(2,i) = P.start(2) + P.loc_init_sigma(2)*zy;
        particles(3,i) = wrap_angle(P.start(3) + P.loc_init_sigma(3)*zt);
        particles(1,i) = min(P.loc_x_max,max(P.loc_x_min,particles(1,i)));
        particles(2,i) = min(P.loc_y_max,max(P.loc_y_min,particles(2,i)));
    end
    weights(:) = 1/N;
    biasSum = 0;
    biasCount = 0;
    lastTicksL = meas(2);
    lastTicksR = meas(3);
    gyroSum = 0;
    gyroCount = 0;
else
    biasSum = e(scalarStart);
    biasCount = e(scalarStart+1);
    lastTicksL = e(scalarStart+2);
    lastTicksR = e(scalarStart+3);
    gyroSum = e(scalarStart+4);
    gyroCount = e(scalarStart+5);
end

% Estimate gyro bias while the robot is still in its startup calibration phase.
if k < P.calib_steps
    biasSum = biasSum + meas(1);
    biasCount = biasCount + 1;
end

gyroSum = gyroSum + meas(1);
gyroCount = gyroCount + 1;

% Execute the particle motion and sensor updates at the configured rate.
if k > 0 && mod(k,P.loc_div) == 0
    if k >= P.calib_steps
        dTicksL = meas(2)-lastTicksL;
        dTicksR = meas(3)-lastTicksR;
        dL = dTicksL*2*pi*P.r/P.cpr;
        dR = dTicksR*2*pi*P.r/P.cpr;
        ds = (dL+dR)/2;

        gyroMean = gyroSum/max(gyroCount,1);
        gyroBias = biasSum/max(biasCount,1);
        dth = (gyroMean-gyroBias)*(P.loc_div*P.Ts);

        % Continuous particle propagation. Noise is small and scales with motion.
        sigmaS = P.loc_motion_sigma_s*(0.5 + abs(ds)/0.05);
        sigmaTh = P.loc_motion_sigma_th*(0.5 + abs(dth)/0.02);
        for i = 1:N
            ds_i = ds + sigmaS*normal_sample(i,k,4);
            dth_i = dth + sigmaTh*normal_sample(i,k,5);
            mid = particles(3,i) + dth_i/2;
            particles(1,i) = particles(1,i) + ds_i*cos(mid);
            particles(2,i) = particles(2,i) + ds_i*sin(mid);
            particles(3,i) = wrap_angle(particles(3,i)+dth_i);

            % Keep hypotheses inside the known simulation road/map domain.
            particles(1,i) = min(P.loc_x_max,max(P.loc_x_min,particles(1,i)));
            particles(2,i) = min(P.loc_y_max,max(P.loc_y_min,particles(2,i)));
        end

        % Camera measurement likelihood: constrains lateral position and heading.
        if meas(4) > 0.5 && meas(5) > 0.5
            sigmaPx = P.loc_r_px;
            for i = 1:N
                zpred = project_lines(particles(2,i),particles(3,i),P);
                logLike = 0;
                for m = 1:P.n_lines
                    residual = meas(5+m)-zpred(m);
                    pHit = exp(-0.5*(residual/sigmaPx)^2);
                    % Robust uniform-outlier component prevents particle collapse.
                    pMix = 0.98*pHit + 0.02/P.img_w;
                    logLike = logLike + log(max(pMix,1e-30));
                end
                weights(i) = weights(i)*exp(max(logLike,-80));
            end
        end

        % Ultrasonic map likelihood: only available in Task 2.
        if meas(9) > 0.5 && P.n_obs > 0
            z = meas(10);
            sigmaRange = P.loc_r_range;
            for i = 1:N
                zpred = ultrasonic_model(particles(1,i),particles(2,i),particles(3,i),P);
                residual = z-zpred;
                pHit = exp(-0.5*(residual/sigmaRange)^2);
                pMix = 0.95*pHit + 0.05/P.us_none;
                weights(i) = weights(i)*max(pMix,1e-30);
            end
        end

        % Normalize in a scaled domain to avoid numerical underflow.
        maxWeight = max(weights);
        if maxWeight > 1e-300
            weights = weights/maxWeight;
            weightSum = sum(weights);
            if weightSum > 1e-300
                weights = weights/weightSum;
            else
                weights(:) = 1/N;
            end
        else
            weights(:) = 1/N;
        end

        % Systematic resampling only when the effective sample size is low.
        sumW2 = sum(weights.^2);
        if sumW2 > 0
            ess = 1/sumW2;
        else
            ess = 0;
        end
        if ess < P.loc_ess_ratio*N
            cdf = zeros(N,1);
            running = 0;
            for i = 1:N
                running = running + weights(i);
                cdf(i) = running;
            end
            cdf(N) = 1;
            u0 = uniform_sample(1,k,9)/N;
            newParticles = zeros(3,N);
            source = 1;
            for j = 1:N
                target = u0+(j-1)/N;
                while source < N && target > cdf(source)
                    source = source+1;
                end
                newParticles(:,j) = particles(:,source);
            end
            particles = newParticles;
            weights(:) = 1/N;

            % Small roughening avoids particle impoverishment after resampling.
            for i = 1:N
                particles(1,i) = particles(1,i) + P.loc_resample_sigma_xy*normal_sample(i,k,10);
                particles(2,i) = particles(2,i) + P.loc_resample_sigma_xy*normal_sample(i,k,11);
                particles(3,i) = wrap_angle(particles(3,i) + ...
                    P.loc_resample_sigma_th*normal_sample(i,k,12));
                particles(1,i) = min(P.loc_x_max,max(P.loc_x_min,particles(1,i)));
                particles(2,i) = min(P.loc_y_max,max(P.loc_y_min,particles(2,i)));
            end
        end
    end

    % Advance cumulative encoder references and clear the gyro accumulator.
    lastTicksL = meas(2);
    lastTicksR = meas(3);
    gyroSum = 0;
    gyroCount = 0;
end

% Store fixed-size particle state for the Unit Delay block.
en(1:particleLength) = particles(:);
en(weightStart:weightStart+N-1) = weights;
en(scalarStart) = biasSum;
en(scalarStart+1) = biasCount;
en(scalarStart+2) = lastTicksL;
en(scalarStart+3) = lastTicksR;
en(scalarStart+4) = gyroSum;
en(scalarStart+5) = gyroCount;

% Estimate pose from the dominant particle cluster, not the global mean of
% potentially separated hypotheses (which could lie between valid modes).
[xhat,beliefXY] = summarize_particles(particles,weights,P);
end

function [xhat,beliefXY] = summarize_particles(particles,weights,P)
N = P.loc_particle_count;
[~,best] = max(weights);
ref = particles(:,best);
clusterWeight = 0;
sx = 0; sy = 0; ss = 0; cc = 0;
for i = 1:N
    dx = particles(1,i)-ref(1);
    dy = particles(2,i)-ref(2);
    dth = wrap_angle(particles(3,i)-ref(3));
    if dx*dx+dy*dy <= P.loc_cluster_radius^2 && abs(dth) <= P.loc_cluster_heading
        wi = weights(i);
        clusterWeight = clusterWeight+wi;
        sx = sx+wi*particles(1,i);
        sy = sy+wi*particles(2,i);
        ss = ss+wi*sin(particles(3,i));
        cc = cc+wi*cos(particles(3,i));
    end
end
if clusterWeight < 0.05
    xhat = ref;
else
    xhat = [sx/clusterWeight; sy/clusterWeight; atan2(ss,cc)];
end

% Weighted 2-D histogram for the live visualization (not the estimator state).
beliefXY = zeros(P.loc_nx*P.loc_ny,1);
for i = 1:N
    ix = floor((particles(1,i)-P.loc_x_min)/P.loc_dx)+1;
    iy = floor((particles(2,i)-P.loc_y_min)/P.loc_dy)+1;
    ix = max(1,min(P.loc_nx,ix));
    iy = max(1,min(P.loc_ny,iy));
    idx = ix+(iy-1)*P.loc_nx;
    beliefXY(idx) = beliefXY(idx)+weights(i);
end
end

function z = normal_sample(i,k,channel)
u1 = uniform_sample(i,k,channel);
u2 = uniform_sample_alt(i,k,channel);
z = sqrt(-2*log(u1))*cos(2*pi*u2);
end

function u = uniform_sample(i,k,channel)
% Deterministic sine hash: repeatable across runs, with well-spread samples.
v = sin(12.9898*double(i) + 78.233*double(k) + ...
    37.719*double(channel))*43758.5453;
u = v-floor(v);
u = min(1-1e-12,max(1e-12,u));
end

function u = uniform_sample_alt(i,k,channel)
% Independent second stream for Box-Muller normal generation.
v = sin(93.9898*double(i) + 67.345*double(k) + ...
    12.345*double(channel) + 0.123)*24634.6345;
u = v-floor(v);
u = min(1-1e-12,max(1e-12,u));
end

function a = wrap_angle(a)
a = atan2(sin(a),cos(a));
end
