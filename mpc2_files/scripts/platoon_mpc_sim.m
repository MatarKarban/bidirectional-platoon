%% platoon_mpc_sim.m  (version 2 - same controller as mpc2.py on the cars)
% Simulation of a vehicle platoon (leader + followers) with the MPC2 controller.
%
% The controller here is a line-by-line copy of mpc2.py:
%   - model  v' = (-v + K*(u - u_dead))/tau,  x' = v  (exact discretisation)
%   - cost: front/rear gap error, front/rear velocity difference (SPAV),
%     throttle and throttle change, one slack per side
%   - desired gap = d_ref + h_eff * v   (OWN speed)
%   - Kalman filter on gap + relative velocity, speed observer, model-error
%     estimate, hold at standstill, stopping check, emergency stop, braking
%   - same interior-point QP solver as on the Raspberry Pi
%
% Car 1 = leader (follows a speed profile), car 2.. = followers.
% Bidirectional SPAV: a follower with a car behind it uses the rear gap
% (on the real cars it comes from the follower behind over ROS).
%
% Gap targets: 20-30 cm while driving, at most ~40 cm.
%   desired gap = d_ref + h_eff * v   (0.15 m at standstill, ~0.29 m at 0.45 m/s)
% NOTE: gaps this small need braking (use_brake = true). Without braking the
% follower gets down to a few cm when the leader stops suddenly.
%
% WHERE TO CHANGE THINGS
%   default_params()   controller settings (same names as mpc2.yaml)
%   true_cars()        how the simulated cars REALLY behave (your step tests)
%   leader_speed_ref() the leader's driving profile
%
% Only base MATLAB is needed (no toolboxes).

clear; close all; clc;

P = default_params();

%% Run the simulation (bidirectional SPAV)
fprintf('Running the platoon simulation ...\n');
log = run_platoon(P);
M = compute_metrics(log, P);

%% Results
fprintf('\n%-6s %9s %12s %9s %10s %10s %9s\n', 'Gap', 'min [m]', 'driving [m]', 'max [m]', ...
        'RMS err[m]', 't<dsafe[s]', 'brake[s]');
for g = 1:numel(M.min_gap)
    fprintf('%-6s %9.3f %12.3f %9.3f %10.3f %10.2f %9.2f\n', sprintf('%d-%d', g, g + 1), ...
        M.min_gap(g), M.mean_driving(g), M.max_gap(g), M.rms_err(g), M.time_below_safe(g), M.brake_time(g));
end
fprintf('Slowest QP solve: %.1f ms\n', M.qp_max_ms);
plot_results(log, P, 'Bidirectional SPAV platoon');

%% Export the controller settings for the cars
write_yaml(P, 'mpc2_from_matlab.yaml');
fprintf('\nController settings written to mpc2_from_matlab.yaml (same format as mpc2.yaml)\n');

%% ------------------------------------------------------------------------
%  Grade 5: scaling with platoon length (uncomment to run)
% -------------------------------------------------------------------------
% for n = [3 5 10 20]
%     Pn = P; Pn.N = n; Pn.d_init = 0.20 * ones(1, n - 1);
%     Mn = compute_metrics(run_platoon(Pn), Pn);
%     fprintf('N = %2d : RMS gap error %.3f m, min gap %.3f m\n', n, max(Mn.rms_err), min(Mn.min_gap));
% end

%% ========================================================================
%                              LOCAL FUNCTIONS
%  ========================================================================

function P = default_params()
    % ---------- CONTROLLER (same names and values as mpc2.yaml) ----------
    % vehicle model (replace with your step-test results)
    P.K = 3.0;  P.tau = 0.35;  P.u_dead = 0.20;  P.u_start = 0.33;  P.u_max = 0.50;
    P.tau_coast = 1.0;  P.tau_coast_front = 0.8;
    % MPC
    P.Ts = 0.10;  P.Np = 20;
    % gap targets: desired gap = d_ref + h_eff*v  (20-30 cm while driving)
    P.d_ref = 0.15;     % gap at standstill [m]
    P.h = 0.30;         % time headway [s]
    P.h_margin = 0.10;  % h_eff >= tau_coast - tau_coast_front + h_margin
    P.d_safe = 0.10;    % minimum gap, soft constraint [m]
    P.d_crit = 0.06;    % emergency stop [m]
    % weights (SPAV: equal gap weight front/rear, (1+hp)/(1-hp) on speeds)
    P.q = 100;  P.wv = 20;  P.hp = 0.5;  P.rho = 5;  P.sig = 150;  P.dw_max = 0.03;
    P.mu_f = 1e5;  P.mu_r = 1e3;
    % safety
    P.start_margin = 0.05;  P.stop_margin = 0.03;  P.stop_filter = 0.1;  P.v_stand = 0.05;
    P.use_brake = true;  P.d_brake = 0.08;  P.brake_level = 0.5;
    % estimation
    P.sens_sigma = 0.010;  P.kf_q_vrel = 1.0;  P.gate = 0.30;
    P.Lv = 0.20;  P.Ld = 0.05;  P.d_max = 0.10;

    % ---------- PLATOON ----------
    P.N      = 3;              % number of cars (1 leader + N-1 followers)
    P.bidir  = true;           % SPAV: middle followers use the rear gap
    P.L      = 0.40;           % car length [m]
    P.d_init = [0.20 0.20];    % start gaps [m] (length N-1)

    % ---------- SIMULATION ----------
    P.Tsim = 32;  P.dt = 0.001;  P.seed = 2;
    P.t_dist = 23;  P.dv_dist = -0.15;   % push on car 2 (speed change) at t_dist
    P.true = true_cars();
    P.sensor = struct('sigma', 0.01, 'drop', 0.05, 'outlier', 0.02, ...
                      'range', [0.02 4.0], 'tick', 2*pi*0.0318/2);   % encoder: 2 magnets
end

function T = true_cars()
    % How the simulated cars REALLY behave. Put your step-test results here.
    % Deliberately different from the controller's model to test robustness.
    % Index 1 = leader, 2 = follower 1, 3 = follower 2 (last value repeats).
    T.K       = [2.5  2.3  2.4];   % m/s per unit throttle
    T.tau     = [0.35 0.40 0.38];  % s
    T.u_dead  = [0.18 0.18 0.19];  % rolling dead zone
    T.u_start = [0.27 0.27 0.28];  % static friction: throttle needed to start
    T.tau_coast = [0.8 0.9 0.95];  % s, coasting
    T.a_brake = 1.5;               % m/s^2 when the ESC brakes
end

function v = leader_speed_ref(t)
    % Leader speed profile [m/s]. The followers do NOT know it in advance.
    if     t < 1,  v = 0.0;
    elseif t < 8,  v = 0.30;
    elseif t < 14, v = 0.45;
    elseif t < 20, v = 0.0;     % sudden stop (leader coasts, no brakes)
    elseif t < 26, v = 0.40;
    else,          v = 0.0;
    end
end

% =========================================================================
function log = run_platoon(P)
    rng(P.seed);
    N = P.N;  Ts = P.Ts;  nsub = round(Ts / P.dt);  nst = round(P.Tsim / Ts);
    T = P.true;
    K = ex(T.K, N); tau = ex(T.tau, N); ud = ex(T.u_dead, N);
    us = ex(T.u_start, N); tc = ex(T.tau_coast, N); dinit = ex(P.d_init, N - 1);

    x = zeros(N, 1);  v = zeros(N, 1);  u = zeros(N, 1);  br = zeros(N, 1);
    for i = 2:N, x(i) = x(i - 1) - P.L - dinit(i - 1); end

    % controllers and encoders for the followers
    C = cell(N, 1);
    for i = 2:N
        C{i} = ctrl_init(P, P.bidir && i < N);
    end
    enc = struct('acc', zeros(N, 1), 'last', -inf(N, 1), 'v', zeros(N, 1));

    log.t = (0:nst - 1)' * Ts;
    log.gap = zeros(nst, N - 1); log.gap_est = nan(nst, N - 1); log.gap_ref = nan(nst, N - 1);
    log.v = zeros(nst, N); log.u = zeros(nst, N); log.brake = zeros(nst, N);
    log.qp_ms = nan(nst, N); log.reason = strings(nst, N);
    disturbed = false;

    for k = 1:nst
        t = (k - 1) * Ts;
        gaps = x(1:end - 1) - x(2:end) - P.L;

        % front sonar of every follower (rear gap of car i = front gap of car i+1)
        z = nan(N, 1);
        for i = 2:N
            z(i) = sonar(gaps(i - 1), P.sensor);
        end

        for i = 2:N
            if C{i}.has_rear
                [C{i}, u(i), br(i), info] = ctrl_step(C{i}, enc.v(i), z(i), z(i + 1));
            else
                [C{i}, u(i), br(i), info] = ctrl_step(C{i}, enc.v(i), z(i), nan);
            end
            log.gap_est(k, i - 1) = info.gap;
            log.gap_ref(k, i - 1) = info.gap_ref;
            log.qp_ms(k, i) = info.solve_ms;
            log.reason(k, i) = info.reason;
        end

        log.gap(k, :) = gaps';  log.v(k, :) = v';  log.u(k, :) = u';  log.brake(k, :) = br';

        % ---- plant: true cars over one sample ----
        vref = leader_speed_ref(t);
        for j = 1:nsub
            tt = t + j * P.dt;
            if vref > 0, v(1) = v(1) + (-v(1) + vref) / tau(1) * P.dt;
            else,        v(1) = v(1) - v(1) / tc(1) * P.dt;
            end
            for i = 2:N
                weff = u(i) - ud(i);
                if v(i) < 0.02 && u(i) < us(i), weff = 0; end      % static friction
                if weff > 0, dv = (-v(i) + K(i) * weff) / tau(i);
                else,        dv = -v(i) / tc(i);                    % coasting
                end
                if br(i) > 0 && v(i) > 0, dv = dv - T.a_brake; end
                v(i) = v(i) + dv * P.dt;
            end
            v = max(v, 0);
            x = x + v * P.dt;
            % coarse wheel encoder: speed from the time between magnet pulses
            for i = 2:N
                enc.acc(i) = enc.acc(i) + v(i) * P.dt;
                if enc.acc(i) >= P.sensor.tick
                    enc.acc(i) = enc.acc(i) - P.sensor.tick;
                    if isfinite(enc.last(i)), enc.v(i) = P.sensor.tick / max(tt - enc.last(i), 1e-3); end
                    enc.last(i) = tt;
                end
            end
        end
        for i = 2:N
            if t - enc.last(i) > 1.0, enc.v(i) = 0; end              % like speed.py
        end
        if ~disturbed && t >= P.t_dist && N > 2
            v(2) = max(v(2) + P.dv_dist, 0);  disturbed = true;
        end
    end
end

function m = sonar(gap, S)
    % HC-SR04: noise, dropouts, echo outliers, limited range. NaN = no reading.
    if rand < S.drop || gap < S.range(1) || gap > S.range(2)
        m = nan;
    else
        m = gap + S.sigma * randn;
        if rand < S.outlier, m = gap + 0.3 + 0.7 * rand; end
    end
end

% =========================================================================
%  CONTROLLER (copy of mpc2.py)
% =========================================================================
function C = ctrl_init(P, has_rear)
    C.p = P;  C.has_rear = has_rear;  Np = P.Np;
    % exact zero-order-hold discretisation
    Ac = [0 1; 0 -1/P.tau];  Bc = [0; P.K/P.tau];
    E = expm([Ac Bc; 0 0 0] * P.Ts);
    C.Ad = E(1:2, 1:2);  C.Bd = E(1:2, 3);
    A3 = [C.Ad [0; 1]; 0 0 1];  B3 = [C.Bd; 0];       % + velocity disturbance d
    C.Spx = zeros(Np, 3); C.Svx = zeros(Np, 3); C.Spu = zeros(Np); C.Svu = zeros(Np);
    for k = 1:Np
        Ak = A3^k;  C.Spx(k, :) = Ak(1, :);  C.Svx(k, :) = Ak(2, :);
        for j = 1:k
            g = A3^(k - j) * B3;  C.Spu(k, j) = g(1);  C.Svu(k, j) = g(2);
        end
    end
    C.t = P.Ts * (1:Np)';
    % no brakes: larger headway if we coast longer than the car in front
    C.h_eff = max(P.h, P.tau_coast - P.tau_coast_front + P.h_margin);

    % constant cost matrices, z = [w(1..Np); s_f; (s_r)]
    hr = has_rear;  ns = 1 + hr;  I = eye(Np);  Zc = zeros(Np, ns);
    C.D = I - diag(ones(Np - 1, 1), -1);
    rows = {[-C.Spu - C.h_eff * C.Svu, Zc], [-C.Svu, Zc]};
    w = {P.q * ones(Np, 1), P.wv * (1 + P.hp * hr) * ones(Np, 1)};
    if hr
        rows = [rows, {[C.Spu, Zc], [C.Svu, Zc]}];
        w = [w, {P.q * ones(Np, 1), P.wv * (1 - P.hp) * ones(Np, 1)}];
    end
    rows = [rows, {[I, Zc], [C.D, Zc]}];
    w = [w, {P.rho * ones(Np, 1), P.sig * ones(Np, 1)}];
    C.Mc = vertcat(rows{:});  C.Wc = vertcat(w{:});
    H = 2 * C.Mc' * (C.Wc .* C.Mc);
    H(Np + 1, Np + 1) = H(Np + 1, Np + 1) + 2 * P.mu_f;
    if hr, H(Np + 2, Np + 2) = H(Np + 2, Np + 2) + 2 * P.mu_r; end
    C.H = (H + H') / 2;

    % inequalities G z <= h
    sf = zeros(Np, ns);  sf(:, 1) = -1;
    G = [C.Spu, sf];                                   % front gap >= d_safe - s_f
    if hr
        sr = zeros(Np, ns);  sr(:, 2) = -1;
        G = [G; -C.Spu, sr];                           % rear gap >= d_safe - s_r
    end
    Gs = zeros(ns, Np + ns);  Gs(:, Np + 1:end) = -eye(ns);
    C.G = [G; C.D, Zc; I, Zc; -I, Zc; Gs];             % rate, w<=wmax, w>=0, s>=0

    % estimator states
    C.kf_f = [];  C.kf_r = [];  C.vhat = 0;  C.dhat = 0;  C.wprev = 0;  C.vpred = nan;  C.vrel_lp = 0;
end

function [C, u, brake, info] = ctrl_step(C, v_meas, d_front, d_rear)
    p = C.p;  Np = p.Np;  T = p.Ts;  wmax = p.u_max - p.u_dead;
    v = max(v_meas, 0);
    info = struct('gap', nan, 'gap_ref', nan, 'solve_ms', nan, 'reason', "no data");
    u = 0;  brake = 0;

    % ---- Kalman filters ----
    if isempty(C.kf_f)
        if isnan(d_front), return; end
        C.kf_f = kf_init(d_front);
    else
        C.kf_f = kf_predict(C.kf_f, T, p);
        if ~isnan(d_front), C.kf_f = kf_update(C.kf_f, d_front, p); end
    end
    if C.has_rear
        if isempty(C.kf_r) && ~isnan(d_rear)
            C.kf_r = kf_init(d_rear);
        elseif ~isempty(C.kf_r)
            C.kf_r = kf_predict(C.kf_r, T, p);
            if ~isnan(d_rear), C.kf_r = kf_update(C.kf_r, d_rear, p); end
        end
    end
    rear_ok = C.has_rear && ~isempty(C.kf_r);

    % ---- speed observer + model-error estimate ----
    if isnan(C.vpred)
        C.vhat = v;
    else
        err = v - C.vpred;
        C.vhat = max(C.vpred + p.Lv * err, 0);
        C.dhat = min(max(C.dhat + p.Ld * err, -p.d_max), p.d_max);
    end
    v = C.vhat;

    df = C.kf_f.x(1);  vf = max(v + C.kf_f.x(2), 0);
    if rear_ok
        dr = C.kf_r.x(1);  vr = max(v - C.kf_r.x(2), 0);
    else
        dr = p.d_ref + C.h_eff * v;  vr = v;
    end

    % ---- QP vectors ----
    x0 = [0; v; C.dhat];
    pfree = C.Spx * x0;  vfree = C.Svx * x0;  t = C.t;
    a = C.Ad(2, 2);  b = C.Bd(2);
    wss = min(max((vf * (1 - a) - C.dhat) / b, 0), wmax);
    e1 = zeros(Np, 1);  e1(1) = C.wprev;

    c = [p.d_ref + C.h_eff * vfree - df - vf * t + pfree;   % front gap
         vfree - vf];                                        % front velocity
    if C.has_rear
        c = [c; p.d_ref + C.h_eff * v - dr - pfree + vr * t; vr - vfree];
    end
    c = [c; wss * ones(Np, 1); e1];
    f = -2 * C.Mc' * (C.Wc .* c);

    hv = df + vf * t - pfree - p.d_safe;
    if C.has_rear, hv = [hv; dr + pfree - vr * t - p.d_safe]; end
    hv = [hv; p.dw_max + e1; wmax * ones(Np, 1); zeros(Np, 1); zeros(1 + C.has_rear, 1)];

    tic;
    [z, ok] = qp_ipm(C.H, f, C.G, hv);
    ok = ok || all(C.G * z <= hv + 1e-5);
    info.solve_ms = 1000 * toc;

    if ok, w = min(max(z(1), 0), wmax); reason = "ok";
    else,  w = 0; reason = "qp_failed";
    end

    % ---- safety layers ----
    gap_ref = p.d_ref + C.h_eff * v;
    if v < p.v_stand && df < gap_ref + p.start_margin
        w = 0; reason = "hold";
    end
    % relative speed low-pass filtered so that sensor noise does not trigger it
    C.vrel_lp = C.vrel_lp + p.stop_filter * (C.kf_f.x(2) - C.vrel_lp);
    vf_lp = max(v + C.vrel_lp, 0);
    stop_need = v * p.tau_coast - vf_lp * p.tau_coast_front + p.stop_margin;
    if df - p.d_safe < stop_need
        w = 0; reason = "stop_check";
        if p.use_brake && v > 0.05 && df - p.d_safe < stop_need - 0.05
            brake = p.brake_level; reason = "brake";
        end
    end
    if df < p.d_brake && v > 0.03
        w = 0;
        if p.use_brake, brake = p.brake_level; reason = "brake"; end
    end
    if df < p.d_crit
        w = 0; reason = "emergency";
        if p.use_brake && v > 0.03, brake = p.brake_level; end
    end

    C.wprev = w;
    C.vpred = a * v + b * w + C.dhat;

    % dead-zone inversion + start kick at standstill
    if w > 1e-3
        u = w + p.u_dead;
        if v < p.v_stand, u = max(u, p.u_start); end
        u = min(u, p.u_max);
    end
    info.gap = df;  info.gap_ref = gap_ref;  info.reason = reason;
end

function kf = kf_init(gap0)
    kf.x = [gap0; 0];  kf.P = diag([0.01 0.25]);  kf.rejects = 0;
end

function kf = kf_predict(kf, T, p)
    F = [1 T; 0 1];
    kf.x = F * kf.x;
    kf.P = F * kf.P * F' + diag([1e-6, p.kf_q_vrel * T]);
end

function kf = kf_update(kf, z, p)
    innov = z - kf.x(1);
    if abs(innov) > p.gate && kf.rejects < 3      % probably an echo
        kf.rejects = kf.rejects + 1;  return;
    end
    kf.rejects = 0;
    Hm = [1 0];
    S = Hm * kf.P * Hm' + p.sens_sigma^2;
    Kg = kf.P * Hm' / S;
    kf.x = kf.x + Kg * innov;
    kf.P = (eye(2) - Kg * Hm) * kf.P;
end

function [z, ok] = qp_ipm(H, f, G, h)
    % Interior-point QP solver (same as on the car):
    %   min 0.5 z'Hz + f'z  s.t.  G z <= h
    n = size(H, 1);  m = size(G, 1);
    z = zeros(n, 1);  s = max(h - G * z, 1);  lam = ones(m, 1);
    fs = 1 + max(abs(f));  hs = 1 + max(abs(h));
    best = z;  best_err = inf;  ok = false;
    for it = 1:40
        rd = H * z + f + G' * lam;
        rp = G * z + s - h;
        mu = (s' * lam) / m;
        ed = max(abs(rd)) / fs;  ep = max(abs(rp)) / hs;
        if ed + ep + mu < best_err
            best_err = ed + ep + mu;  best = z;
            ok = ed < 1e-4 && ep < 1e-6 && mu < 1e-5;
        end
        if ed < 1e-7 && ep < 1e-8 && mu < 1e-8, ok = true; return; end
        W = lam ./ s;
        Km = H + G' * (W .* G);
        Km = Km + (1e-12 * trace(Km) / n) * eye(n);
        % predictor
        [dz, ds, dl] = ipm_dir(Km, G, rd, rp, W, s, lam, s .* lam);
        al = min(step_len(s, ds), step_len(lam, dl));
        sigma = (((s + al * ds)' * (lam + al * dl) / m) / mu)^3;
        % corrector
        [dz, ds, dl] = ipm_dir(Km, G, rd, rp, W, s, lam, s .* lam + ds .* dl - sigma * mu);
        al = 0.99 * min(step_len(s, ds), step_len(lam, dl));
        z = z + al * dz;  s = s + al * ds;  lam = lam + al * dl;
    end
    z = best;
end

function [dz, ds, dl] = ipm_dir(Km, G, rd, rp, W, s, lam, rc)
    dz = Km \ (-rd - G' * (W .* rp - rc ./ s));
    dl = W .* (G * dz + rp) - rc ./ s;
    ds = -(rc + s .* dl) ./ lam;
end

function a = step_len(v, dv)
    neg = dv < 0;
    if any(neg), a = min(1, min(-v(neg) ./ dv(neg))); else, a = 1; end
end

% =========================================================================
%  METRICS, PLOTS, EXPORT
% =========================================================================
function M = compute_metrics(log, P)
    m = log.t > 3;                                  % skip start-up
    driving = m & log.v(:, 1) > 0.2;                % leader driving
    e = log.gap - log.gap_ref;
    M.min_gap = min(log.gap, [], 1);
    M.max_gap = max(log.gap(m, :), [], 1);
    M.mean_driving = mean(log.gap(driving, :), 1);
    M.rms_err = sqrt(mean(e(m, :).^2, 1, 'omitnan'));
    M.time_below_safe = sum(log.gap < P.d_safe, 1) * P.Ts;
    M.brake_time = sum(log.brake(:, 2:end) > 0, 1) * P.Ts;
    M.qp_max_ms = max(log.qp_ms(:), [], 'omitnan');
end

function plot_results(log, P, name)
    N = size(log.v, 2);  t = log.t;
    figure('Name', ['Results: ' name], 'Position', [100 100 900 800]);
    for g = 1:N - 1
        subplot(N + 1, 1, g); hold on; grid on;
        plot(t, log.gap(:, g), 'LineWidth', 1.5, 'DisplayName', 'true gap');
        plot(t, log.gap_est(:, g), '--', 'LineWidth', 1.0, 'DisplayName', 'estimated (Kalman)');
        plot(t, log.gap_ref(:, g), 'k:', 'LineWidth', 1.2, 'DisplayName', 'desired gap');
        yline(P.d_safe, 'r--', 'd_{safe}', 'HandleVisibility', 'off');
        yline(0.20, 'g:', 'HandleVisibility', 'off');  yline(0.30, 'g:', '20-30 cm', 'HandleVisibility', 'off');
        yline(0.40, 'm:', 'max 40 cm', 'HandleVisibility', 'off');
        ylim([0 0.6]);
        ylabel(sprintf('Gap %d-%d [m]', g, g + 1)); legend('Location', 'best');
        if g == 1, title(name); end
    end
    subplot(N + 1, 1, N); hold on; grid on;
    for i = 1:N
        plot(t, log.v(:, i), 'LineWidth', 1.3, 'DisplayName', car_name(i));
    end
    ylabel('Speed [m/s]'); legend('Location', 'best');
    subplot(N + 1, 1, N + 1); hold on; grid on;
    for i = 2:N
        stairs(t, log.u(:, i), 'LineWidth', 1.2, 'DisplayName', [car_name(i) ' throttle']);
        if any(log.brake(:, i) > 0)
            stairs(t, -log.brake(:, i), ':', 'DisplayName', [car_name(i) ' brake']);
        end
    end
    ylabel('Throttle u'); xlabel('Time [s]'); legend('Location', 'best');
end

function n = car_name(i)
    if i == 1, n = 'leader'; else, n = sprintf('follower %d', i - 1); end
end

function write_yaml(P, fname)
    % Writes the controller settings in the same format as mpc2.yaml
    fl = {'K','tau','u_dead','u_start','u_max','tau_coast','tau_coast_front','Ts', ...
          'd_ref','h','h_margin','d_safe','d_crit','q','wv','hp','rho','sig','dw_max','start_margin','stop_filter', ...
          'd_brake','brake_level','sens_sigma','Lv','Ld'};
    fid = fopen(fname, 'w');
    fprintf(fid, '# Written by platoon_mpc_sim.m\n/**:\n  ros__parameters:\n');
    for k = 1:numel(fl)
        fprintf(fid, '    %s: %.4f\n', fl{k}, P.(fl{k}));   % always with decimals (float)
    end
    fprintf(fid, '    Np: %d\n', P.Np);
    fprintf(fid, '    use_brake: %s\n', mat2str(logical(P.use_brake)));
    fprintf(fid, '    front_topic: sonar_dist\n    rear_topic: ''''\n');
    fprintf(fid, '    speed_topic: encoder_speed_mps\n    sensor_timeout: 0.5000\n    sensor_offset: 0.0000\n');
    fclose(fid);
end

function S = merge_struct(S, T)
    f = fieldnames(T);
    for k = 1:numel(f), S.(f{k}) = T.(f{k}); end
end

function y = ex(x, n)
    % expand a per-car vector to length n (repeat the last value)
    if numel(x) >= n, y = x(1:n); else, y = [x, repmat(x(end), 1, n - numel(x))]; end
end
