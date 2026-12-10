%% identify_vehicle.m  (version 2 - uses the wheel encoder, not the sonar)
% Identifies the car model used by the MPC from step tests made with step_test.py:
%
%     v' = (-v + K*(u - u_dead)) / tau     while driving (u > u_dead)
%     v' = -v / tau_coast                  when coasting (no brakes)
%
% Position comes from the encoder tick count (one tick = 0.1 m of travel).
% This is much more reliable than the ultrasonic sensor (no echoes, no wall
% needed). Works with and without a start kick (step_test.py --kick).
%
% Per test:   steady speed v_ss (slope of position over the last 1.5 s),
%             check that the car really reached a steady speed,
%             coasting time constant tau_coast, start delay.
% All tests:  v_ss = K*(u - u_dead)  -> K and u_dead (straight-line fit),
%             tau from one fit to all tests using the measured throttle.
%
% Put the CSV files in a folder 'step_data' next to this file.
% Only base MATLAB is needed.

clear; close all; clc;

folder = 'step_data';
car    = 'follower1';
TICK   = 2*pi*0.0318/2;        % m per encoder tick (wheel radius 31.8 mm, 2 magnets)
WIN    = 1.5;                  % s, window for the steady speed

files = dir(fullfile(folder, [car '_u*.csv']));
if isempty(files), error('No files found: %s', fullfile(folder, [car '_u*.csv'])); end
nf = numel(files);
R  = struct('name', {}, 'u', {}, 'vss', {}, 'steady', {}, 'tauc', {}, 'delay', {}, ...
            't', {}, 'uu', {}, 'tt', {}, 'xx', {}, 'tfirst', {}, 'toff', {});

figure('Name', ['Step tests ' car], 'Position', [80 80 1000 220*nf]);
for n = 1:nf
    T = readtable(fullfile(folder, files(n).name), 'TreatAsMissing', {'nan', 'NaN'});
    t = T.t;  u = T.u;  tk = T.ticks;
    ok = tk >= 0;
    if nnz(ok) < 5, warning('%s: no encoder data, skipped', files(n).name); continue; end
    k0 = tk(find(ok, 1));
    x  = (tk - k0) * TICK;
    first = [true; diff(tk) ~= 0] & ok;          % samples where a new tick arrived
    tt = t(first);  xx = x(first);

    on   = find(u > 0);
    t1   = t(on(1));
    toff = t(on(end)) + median(diff(t));
    uh   = median(u(t > toff - 1.0 & t < toff));  % throttle held at the end (after any kick)
    imove = find(xx > 0.5*TICK, 1);
    if isempty(imove), warning('%s: the car did not move, skipped', files(n).name); continue; end
    tfirst = tt(imove);

    [vss, nt] = slope_fit(tt, xx, toff - WIN, toff);
    vprev     = slope_fit(tt, xx, toff - 2*WIN, toff - WIN);
    steady = isfinite(vss) && isfinite(vprev) && abs(vss - vprev) < 0.15 * max(vss, 0.05) && nt >= 3;

    % coasting:  x = x2 + v2*tau_c*(1 - exp(-s/tau_c))
    m = tt >= toff;  tauc = NaN;
    if nnz(m) >= 4
        s = tt(m) - toff;  xc = xx(m);
        c2 = @(q) sum((xc - (q(1) + q(2)*exp(q(3))*(1 - exp(-s/exp(q(3)))))).^2);
        q = fminsearch(c2, [xc(1), max(vss, 0.1), log(0.6)], optimset('MaxIter', 4000, 'TolX', 1e-7, 'TolFun', 1e-10));
        tauc = exp(q(3));
        if tauc > 5, tauc = NaN; end             % car stopped against something
    end

    R(end + 1) = struct('name', files(n).name, 'u', uh, 'vss', vss, 'steady', steady, ...
        'tauc', tauc, 'delay', tfirst - t1, 't', t, 'uu', u, 'tt', tt, 'xx', xx, ...
        'tfirst', tfirst, 'toff', toff);

    subplot(nf, 1, n); hold on; grid on;
    plot(tt, xx, 'o', 'Color', [0.5 0.5 0.5], 'DisplayName', 'encoder position');
    xline(t1, 'k:', 'throttle on');  xline(toff, 'k:', 'throttle off');
    patch([toff - WIN toff toff toff - WIN], [0 0 max(xx) max(xx)], 'g', 'FaceAlpha', 0.1, ...
          'EdgeColor', 'none', 'DisplayName', 'steady-speed window');
    ylabel('position [m]');
    title(sprintf('u = %.2f   v_{ss} = %.2f m/s   %s', uh, vss, ternary(steady, 'steady', 'NOT steady')));
end

%% Per-test table
fprintf('\n%-30s %6s %8s %8s %10s %9s\n', 'file', 'u', 'v_ss', 'steady', 'tau_coast', 'delay[s]');
for r = R
    fprintf('%-30s %6.2f %8.2f %8s %10.2f %9.2f\n', r.name, r.u, r.vss, ternary(r.steady, 'yes', 'NO'), r.tauc, r.delay);
end

%% K and u_dead from the steady tests
S = R([R.steady] & [R.vss] > 0.05);
if numel(S) < 2
    fprintf(['\nOnly %d test(s) reached a steady speed - K and u_dead cannot be found.\n' ...
             'Make the throttle-on time longer (--t_on 4) and use lower throttle values,\n' ...
             'with a kick to get the car rolling (--kick 0.55).\n'], numel(S));
    return
end
c = polyfit([S.u], [S.vss], 1);
K = c(1);  u_dead = -c(2) / c(1);
R2 = 1 - sum(([S.vss] - polyval(c, [S.u])).^2) / sum(([S.vss] - mean([S.vss])).^2);

figure('Name', 'Steady speed vs throttle'); hold on; grid on;
plot([S.u], [S.vss], 'o', 'MarkerSize', 8, 'LineWidth', 1.5);
uu = linspace(u_dead, max([S.u]) * 1.05, 50);
plot(uu, K * (uu - u_dead), 'LineWidth', 1.5);
xlabel('throttle u'); ylabel('steady speed v_{ss} [m/s]');
title(sprintf('K = %.2f m/s per unit, u_{dead} = %.3f, R^2 = %.3f', K, u_dead, R2));

%% tau: one fit to all tests, simulating the measured throttle u(t)
tau = fminbnd(@(ta) tau_cost(ta, R, K, u_dead), 0.05, 3.0, optimset('TolX', 1e-3));

%% Result
fprintf('\n===== Model for %s =====\n', car);
fprintf('K         = %.3f   (m/s per unit throttle)\n', K);
fprintf('u_dead    = %.3f\n', u_dead);
fprintf('tau       = %.3f s\n', tau);
fprintf('tau_coast = %.3f s\n', median([R.tauc], 'omitnan'));
fprintf('start delay (median) = %.2f s,  linearity R^2 = %.3f\n', median([R.delay]), R2);
fprintf('u_start: the lowest throttle that starts the car without a kick (separate test)\n');

%% ------------------------------------------------------------------------
function [v, n] = slope_fit(tt, xx, a, b)
    m = tt >= a & tt <= b;  n = nnz(m);
    if n >= 3, p = polyfit(tt(m), xx(m), 1); v = p(1); else, v = NaN; end
end

function J = tau_cost(ta, R, K, ud)
    % for each test the exact start time is unknown: search it near the first tick
    J = 0;
    for r = R
        best = inf;
        for ts = (r.tfirst - 0.6):0.02:r.tfirst
            X = sim_pos(ta, r.t, r.uu, ts, K, ud);
            m = r.tt >= ts & r.tt <= r.toff;
            best = min(best, sum((r.xx(m) - interp1(r.t, X, r.tt(m))).^2));
        end
        J = J + best;
    end
end

function X = sim_pos(ta, t, u, ts, K, ud)
    v = 0;  X = zeros(size(t));
    for i = 2:numel(t)
        dt = t(i) - t(i - 1);
        if t(i) > ts
            w = u(i - 1) - ud;
            if w > 0, v = v + (-v + K * w) / ta * dt; end
            v = max(v, 0);
        end
        X(i) = X(i - 1) + v * dt;
    end
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end
