#!/usr/bin/env python3
"""
sim_mpc2.py - offline test of the MPC2 controller (no ROS needed).

Simulates the leader and one follower with a realistic plant:
dead zone, static friction, no brakes (coasting), model error,
noisy 10 Hz sonar with dropouts and echo outliers, and a coarse
wheel encoder (2 magnets per wheel turn).

Run on your laptop or on the car:
    python3 sim_mpc2.py            (prints metrics)
    python3 sim_mpc2.py --plot     (also shows plots, needs matplotlib)
"""
import argparse
import math
import sys

import os

import numpy as np

# find mpc2.py: next to this file, or in the follower package of the repo
_here = os.path.dirname(os.path.abspath(__file__))
for _p in (_here, os.path.join(_here, '..', 'src', 'follower', 'follower')):
    if os.path.exists(os.path.join(_p, 'mpc2.py')):
        sys.path.insert(0, _p)
        break
from mpc2 import PlatoonMPC, DEFAULTS, SOLVER  # noqa: E402


def leader_vref(t):
    if t < 1:
        return 0.0
    if t < 8:
        return 0.30
    if t < 14:
        return 0.45
    if t < 20:
        return 0.0          # sudden stop (coasting)
    if t < 26:
        return 0.40
    return 0.0


def run(params=None, Tsim=32.0, seed=2, plot=False):
    rng = np.random.default_rng(seed)
    P = dict(DEFAULTS)
    if params:
        P.update(params)
    ctrl = PlatoonMPC(P, has_rear=False)

    # "true" cars (deliberately different from the controller's model)
    K_true, tau_true, ud_true, ustart_true, tauc_true = 2.3, 0.40, 0.18, 0.27, 0.9
    tauL, taucL = 0.35, 0.8
    L, dt, Ts = 0.40, 0.001, P['Ts']
    xL, vL = 0.0, 0.0
    xF, vF = -L - 0.35, 0.0           # start gap 35 cm
    u = 0.0
    brake = 0.0
    a_brake = 1.5                      # deceleration when the ESC brakes [m/s^2]
    tick_len = 2 * math.pi * 0.0318 / 2
    dist_since_tick, last_tick_t, enc_speed = 0.0, None, 0.0

    log = {k: [] for k in ('t', 'gap', 'vL', 'vF', 'u', 'gap_est', 'gap_ref', 'ms', 'brake')}
    nsub = int(round(Ts / dt))
    steps = int(Tsim / Ts)
    for k in range(steps):
        t = k * Ts
        gap = xL - xF - L
        # sonar: noise, 5 % dropouts, 2 % echo outliers, valid 0.02..2.5 m
        if rng.random() < 0.05 or not (0.02 < gap < 2.5):
            z = None
        else:
            z = gap + rng.normal(0, 0.01)
            if rng.random() < 0.02:
                z = gap + rng.uniform(0.3, 1.0)
        u, info = ctrl.step(enc_speed, z, None, new_front=z is not None)
        brake = info.get('brake', 0.0)

        log['t'].append(t); log['gap'].append(gap); log['vL'].append(vL); log['vF'].append(vF)
        log['u'].append(u); log['brake'].append(brake); log['gap_est'].append(info.get('gap', np.nan))
        log['gap_ref'].append(ctrl.p['d_ref'] + ctrl.p['h_eff'] * vF); log['ms'].append(info.get('solve_ms', 0))

        for _ in range(nsub):
            vr = leader_vref(t)
            vL += ((-vL + vr) / tauL if vr > 0 else -vL / taucL) * dt
            weff = u - ud_true
            if vF < 0.02 and u < ustart_true:
                weff = 0.0                        # static friction
            if weff > 0:
                vF += (-vF + K_true * weff) / tau_true * dt
            else:
                vF += -vF / tauc_true * dt
            if brake > 0 and vF > 0:
                vF -= a_brake * dt
            vL, vF = max(vL, 0), max(vF, 0)
            xL += vL * dt
            xF += vF * dt
            dist_since_tick += vF * dt
            if dist_since_tick >= tick_len:
                dist_since_tick -= tick_len
                now = t
                if last_tick_t is not None and now > last_tick_t:
                    enc_speed = tick_len / max(now - last_tick_t, 1e-3)
                last_tick_t = now
        if last_tick_t is not None and t - last_tick_t > 1.0:
            enc_speed = 0.0                       # like speed.py timeout

    for k in log:
        log[k] = np.array(log[k])
    m = log['t'] > 3
    err = log['gap'] - log['gap_ref']
    print(f"solver            : {SOLVER}")
    print(f"min gap           : {log['gap'].min():.3f} m   (d_safe = {P['d_safe']})")
    print(f"max |gap error|   : {np.abs(err[m]).max():.3f} m")
    print(f"RMS gap error     : {np.sqrt(np.mean(err[m] ** 2)):.3f} m")
    print(f"max speed follower: {log['vF'].max():.2f} m/s, leader {log['vL'].max():.2f} m/s")
    print(f"time braking      : {np.sum(log['brake'] > 0) * Ts:.1f} s")
    print(f"solve time        : mean {log['ms'].mean():.1f} ms, max {log['ms'].max():.1f} ms")

    if plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, sharex=True, figsize=(9, 8))
        ax[0].plot(log['t'], log['gap'], label='true gap')
        ax[0].plot(log['t'], log['gap_est'], '--', label='estimated gap')
        ax[0].plot(log['t'], log['gap_ref'], 'k:', label='desired gap')
        ax[0].axhline(P['d_safe'], color='r', ls='--', label='d_safe')
        ax[0].set_ylabel('gap [m]'); ax[0].legend(); ax[0].grid()
        ax[1].plot(log['t'], log['vL'], label='leader'); ax[1].plot(log['t'], log['vF'], label='follower')
        ax[1].set_ylabel('speed [m/s]'); ax[1].legend(); ax[1].grid()
        ax[2].step(log['t'], log['u'], where='post'); ax[2].set_ylabel('throttle u'); ax[2].grid()
        ax[2].set_xlabel('time [s]')
        plt.tight_layout(); plt.show()
    return log


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--plot', action='store_true')
    a = ap.parse_args()
    run(plot=a.plot)
