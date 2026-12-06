#!/usr/bin/env python3
"""
mpc2.py - distributed MPC for one follower car (ROS 2, Python).

Design (same as platoon_mpc_sim.m):
  * Model per car:  v' = (-v + K*(u - u_dead)) / tau,   x' = v
    exact zero-order-hold discretisation, plus a constant velocity
    disturbance d (offset-free MPC).
  * Decision variables: throttle above dead zone w(1..Np), slacks.
  * Cost: front gap error, front velocity difference, (optional) rear gap
    and rear velocity difference with SPAV weighting (1+hp)/(1-hp),
    throttle deviation from steady state, throttle changes, slacks.
  * Constraints: front gap >= d_safe - s_f, rear gap >= d_safe - s_r,
    0 <= w <= u_max - u_dead, throttle increase <= dw_max per sample.
  * Only local measurements: sonar distance(s) + own encoder speed.
    The car in front is predicted with constant velocity (Kalman filter
    on gap and relative velocity).
  * Safety: sensor timeout, emergency stop below d_crit, QP failure -> coast.

Solver: small built-in interior-point QP solver (numpy only, exact and
fast for this problem size). OSQP was too inaccurate here.

The controller core (class PlatoonMPC) does not need ROS, so it can be
tested offline with sim_mpc2.py.
"""
import math
import time

import numpy as np

from scipy.linalg import expm

SOLVER = 'IPM (built-in)'


# ---------------------------------------------------------------------------
#  Default parameters (estimates - replace with your step-test results)
# ---------------------------------------------------------------------------
DEFAULTS = dict(
    # model (throttle u = value on <car>/motor_throttle, 0..1)
    K=3.0,               # steady-state speed per unit throttle above dead zone [m/s]
    tau=0.35,            # time constant when driving [s]
    u_dead=0.20,         # throttle below which the car does not move (rolling)
    u_start=0.33,        # minimum throttle to start from standstill (static friction)
    u_max=0.50,          # max throttle sent (keep = max_throttle used for the leader margin)
    # MPC
    Ts=0.10,             # sample time [s]
    Np=20,               # horizon (2.0 s)
    d_ref=0.30,          # desired gap at standstill [m]
    h=0.40,              # time headway [s]: desired gap = d_ref + h*v (own speed)
    d_safe=0.18,         # minimum gap (soft constraint) [m]
    d_crit=0.08,         # emergency stop [m]
    q=100.0,             # gap error weight (front and rear equal)
    wv=20.0,             # velocity difference weight
    hp=0.5,              # velocity asymmetry (SPAV)
    rho=5.0,             # throttle deviation from steady state
    sig=150.0,            # throttle change weight
    dw_max=0.03,         # max throttle increase per sample (decrease is free)
    mu_f=1e5,            # slack weight front
    mu_r=1e3,            # slack weight rear
    Lv=0.20,             # speed observer gain (trust in encoder per sample)
    Ld=0.05,             # disturbance (model error) estimator gain
    d_max=0.10,          # limit of disturbance estimate [m/s per sample]
    tau_coast=1.0,       # own coasting time constant [s] (no brakes)
    tau_coast_front=0.8, # coasting time constant of the car in front [s]
    stop_margin=0.03,    # extra margin in the stopping check [m]
    start_margin=0.08,   # standing still: only start if gap > desired gap + this [m]
    use_brake=False,      # brake with the ESC (reverse signal) near the hard limit
    d_brake=0.12,        # brake if the gap gets smaller than this while moving [m]
    brake_level=0.5,     # reverse command while braking (0..1, scaled by motor_driver)
    # estimation
    sens_sigma=0.010,    # sonar noise std [m]
    kf_q_vrel=1.0,       # process noise for relative velocity
    gate=0.30,           # reject sonar jumps larger than this [m]
    v_stand=0.05,        # below this speed the car is considered standing [m/s]
)


def qp_ipm(H, f, G, h, max_iter=40):
    """Dense primal-dual interior point method (Mehrotra predictor-corrector) for
           min 0.5 z'Hz + f'z   s.t.  G z <= h
    Small problems only (tens of variables). Returns (z, ok, iterations)."""
    n, m = H.shape[0], G.shape[0]
    z = np.zeros(n)
    s = np.maximum(h - G @ z, 1.0)
    lam = np.ones(m)
    fs = 1.0 + np.abs(f).max()
    hs = 1.0 + np.abs(h).max()
    best, best_err = (z.copy(), False), np.inf
    I = np.eye(n)
    for it in range(1, max_iter + 1):
        rd = H @ z + f + G.T @ lam
        rp = G @ z + s - h
        mu = s @ lam / m
        e_d, e_p = np.abs(rd).max() / fs, np.abs(rp).max() / hs
        err = e_d + e_p + mu
        if err < best_err:
            best_err, best = err, (z.copy(), e_d < 1e-4 and e_p < 1e-6 and mu < 1e-5)
        if e_d < 1e-7 and e_p < 1e-8 and mu < 1e-8:
            return z, True, it
        W = lam / s
        Kmat = H + G.T @ (W[:, None] * G)
        Kmat += (1e-12 * np.trace(Kmat) / n) * I

        def solve(rc):
            dz = np.linalg.solve(Kmat, -rd - G.T @ (W * rp - rc / s))
            dlam = W * (G @ dz + rp) - rc / s
            ds = -(rc + s * dlam) / lam
            return dz, ds, dlam

        def step_len(v, dv):
            neg = dv < 0
            return min(1.0, float((-v[neg] / dv[neg]).min())) if np.any(neg) else 1.0

        rc = s * lam                                   # predictor
        dz, ds, dlam = solve(rc)
        a = min(step_len(s, ds), step_len(lam, dlam))
        sigma = (((s + a * ds) @ (lam + a * dlam) / m) / mu) ** 3
        rc = s * lam + ds * dlam - sigma * mu          # corrector
        dz, ds, dlam = solve(rc)
        a = 0.99 * min(step_len(s, ds), step_len(lam, dlam))
        z, s, lam = z + a * dz, s + a * ds, lam + a * dlam
    return best[0], best[1], max_iter


class GapKF:
    """Kalman filter for [gap, d(gap)/dt] with constant-velocity model."""

    def __init__(self, gap0, P):
        self.x = np.array([gap0, 0.0])
        self.P = np.diag([0.01, 0.25])
        self.p = P
        self.rejects = 0

    def predict(self, T):
        F = np.array([[1.0, T], [0.0, 1.0]])
        Q = np.diag([1e-6, self.p['kf_q_vrel'] * T])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, z):
        innov = z - self.x[0]
        if abs(innov) > self.p['gate'] and self.rejects < 3:
            self.rejects += 1            # probably an echo / outlier
            return False
        self.rejects = 0
        H = np.array([1.0, 0.0])
        S = H @ self.P @ H + self.p['sens_sigma'] ** 2
        Kg = self.P @ H / S
        self.x = self.x + Kg * innov
        self.P = self.P - np.outer(Kg, H @ self.P)
        return True


class PlatoonMPC:
    """Controller core, independent of ROS."""

    def __init__(self, params=None, has_rear=False):
        self.p = dict(DEFAULTS)
        if params:
            self.p.update(params)
        self.has_rear = has_rear
        self._build_prediction()
        self._build_qp_structure()
        self.kf_f = None
        self.kf_r = None
        self.dhat = 0.0
        self.wprev = 0.0
        self.vpred = None
        self.vhat = 0.0
        self.last = {}

    # ---------------- prediction model ----------------
    def _build_prediction(self):
        p = self.p
        K, tau, T, Np = p['K'], p['tau'], p['Ts'], int(p['Np'])
        Ac = np.array([[0, 1], [0, -1 / tau]])
        Bc = np.array([[0], [K / tau]])
        M = np.zeros((3, 3))
        M[:2, :2] = Ac
        M[:2, 2:] = Bc
        E = expm(M * T)
        self.Ad, self.Bd = E[:2, :2], E[:2, 2]
        A3 = np.zeros((3, 3))
        A3[:2, :2] = self.Ad
        A3[1, 2] = 1.0
        A3[2, 2] = 1.0
        B3 = np.array([self.Bd[0], self.Bd[1], 0.0])
        self.Spx = np.zeros((Np, 3))
        self.Svx = np.zeros((Np, 3))
        self.Spu = np.zeros((Np, Np))
        self.Svu = np.zeros((Np, Np))
        for k in range(1, Np + 1):
            Ak = np.linalg.matrix_power(A3, k)
            self.Spx[k - 1] = Ak[0]
            self.Svx[k - 1] = Ak[1]
            for j in range(1, k + 1):
                g = np.linalg.matrix_power(A3, k - j) @ B3
                self.Spu[k - 1, j - 1] = g[0]
                self.Svu[k - 1, j - 1] = g[1]
        self.Np = Np
        self.t = T * np.arange(1, Np + 1)
        # No brakes: if we coast longer than the car in front, we need a larger
        # time headway so that a sudden stop of the front car never closes the gap.
        p['h_eff'] = max(p['h'], p['tau_coast'] - p['tau_coast_front'] + 0.25)

    def _build_qp_structure(self):
        """Constant matrices. z = [w(1..Np), s_f, (s_r)] with one slack per side."""
        p, Np, hr = self.p, self.Np, self.has_rear
        I = np.eye(Np)
        Zc = np.zeros((Np, 1 + hr))              # slack columns
        self.D = I - np.eye(Np, k=-1)
        self.nz = Np + 1 + hr
        rows, w = [], []

        def add(Mr, weight):
            rows.append(np.hstack([Mr, Zc]))
            w.append(np.full(Np, weight))
        # front gap error with headway on OWN predicted speed: gap - d_ref - h*v
        add(-self.Spu - p['h_eff'] * self.Svu, p['q'])         # front gap
        add(-self.Svu, p['wv'] * (1 + p['hp'] * hr))            # front velocity
        if hr:
            add(self.Spu, p['q'])                               # rear gap
            add(self.Svu, p['wv'] * (1 - p['hp']))              # rear velocity
        add(I, p['rho'])                                        # throttle
        add(self.D, p['sig'])                                   # throttle change
        self.Mc = np.vstack(rows)
        self.Wc = np.concatenate(w)
        H = 2 * self.Mc.T @ (self.Wc[:, None] * self.Mc)
        H[Np, Np] += 2 * p['mu_f']                              # slack penalties
        if hr:
            H[Np + 1, Np + 1] += 2 * p['mu_r']
        self.H = (H + H.T) / 2

        # Inequalities G z <= h (h is filled in each step)
        sf = np.zeros((Np, 1 + hr)); sf[:, 0] = -1.0
        G = [np.hstack([self.Spu, sf])]                         # front gap >= d_safe - s_f
        if hr:
            sr = np.zeros((Np, 2)); sr[:, 1] = -1.0
            G.append(np.hstack([-self.Spu, sr]))                # rear gap >= d_safe - s_r
        G.append(np.hstack([self.D, Zc]))                       # throttle increase
        G.append(np.hstack([I, Zc]))                            # w <= wmax
        G.append(np.hstack([-I, Zc]))                           # w >= 0
        Gs = np.zeros((1 + hr, self.nz)); Gs[:, Np:] = -np.eye(1 + hr)
        G.append(Gs)                                            # slacks >= 0
        self.G = np.vstack(G)

    # ---------------- one control step ----------------
    def step(self, v_meas, d_front, d_rear=None, new_front=True, new_rear=True):
        """
        v_meas  : own speed from encoder [m/s]
        d_front : latest front sonar distance [m] or None (no reading)
        d_rear  : latest rear sonar distance [m] or None (only if has_rear)
        new_*   : True if the reading is new since the last call
        Returns throttle u (0..u_max) and a dict with debug values.
        """
        p, Np, T = self.p, self.Np, self.p['Ts']
        wmax = p['u_max'] - p['u_dead']
        v = max(v_meas, 0.0)

        # --- estimators ---
        if self.kf_f is None:
            if d_front is None:
                return 0.0, {'reason': 'no front distance yet'}
            self.kf_f = GapKF(d_front, p)
        else:
            self.kf_f.predict(T)
            if new_front and d_front is not None:
                self.kf_f.update(d_front)
        if self.has_rear:
            if self.kf_r is None and d_rear is not None:
                self.kf_r = GapKF(d_rear, p)
            elif self.kf_r is not None:
                self.kf_r.predict(T)
                if new_rear and d_rear is not None:
                    self.kf_r.update(d_rear)
        rear_ok = self.has_rear and self.kf_r is not None

        # own speed: model-based observer corrected by the (coarse) encoder
        if self.vpred is None:
            self.vhat = v
        else:
            err = v - self.vpred
            self.vhat = max(self.vpred + p['Lv'] * err, 0.0)
            self.dhat += p['Ld'] * err
            self.dhat = float(np.clip(self.dhat, -p['d_max'], p['d_max']))
        v_enc = v
        v = self.vhat

        df, vrel_f = self.kf_f.x
        vf = max(v + vrel_f, 0.0)
        if rear_ok:
            dr, vrel_r = self.kf_r.x
            vr = max(v - vrel_r, 0.0)
        else:
            # no rear data: assume the car behind sits at its target gap, same speed
            dr, vr = p['d_ref'] + p['h_eff'] * v, v

        # --- QP vectors ---
        x0 = np.array([0.0, v, self.dhat])
        pfree = self.Spx @ x0
        vfree = self.Svx @ x0
        a, b = self.Ad[1, 1], self.Bd[1]
        wss = float(np.clip((vf * (1 - a) - self.dhat) / b, 0.0, wmax))
        e1 = np.zeros(Np)
        e1[0] = self.wprev
        t = self.t

        c = [p['d_ref'] + p['h_eff'] * vfree - df - vf * t + pfree,  # front gap
             vfree - vf]                                          # front vel
        if self.has_rear:
            c += [p['d_ref'] + p['h_eff'] * v - dr - pfree + vr * t,  # rear gap
                  vr - vfree]                                     # rear vel
        c += [np.full(Np, wss), e1]
        c = np.concatenate(c)
        f = -2 * self.Mc.T @ (self.Wc * c)

        hv = [df + vf * t - pfree - p['d_safe']]
        if self.has_rear:
            hv.append(dr + pfree - vr * t - p['d_safe'])
        hv += [p['dw_max'] + e1, np.full(Np, wmax), np.zeros(Np), np.zeros(1 + self.has_rear)]
        hv = np.concatenate(hv)

        # --- solve ---
        t0 = time.perf_counter()
        z, ok, iters = qp_ipm(self.H, f, self.G, hv)
        ok = ok or bool(np.all(self.G @ z <= hv + 1e-5))       # feasible = usable
        solve_ms = 1000 * (time.perf_counter() - t0)

        if ok:
            w = float(np.clip(z[0], 0.0, wmax))
            slack = float(max(z[Np:].max(), 0.0))
            self._z = z
        else:
            w, slack = 0.0, float('nan')

        reason = 'ok' if ok else 'qp_failed'
        # Standing still: do not creep forward for a small gap error, the
        # start-up kick (u_start) would push the car too close.
        gap_ref = p['d_ref'] + p['h_eff'] * v
        if v < p['v_stand'] and df < gap_ref + p['start_margin']:
            w, reason = 0.0, 'hold'
        # Stopping check: if the car in front coasted to a stop right now,
        # could we still stop (by coasting) before d_safe? If not: cut throttle.
        stop_need = v * p['tau_coast'] - vf * p['tau_coast_front'] + p['stop_margin']
        brake = 0.0
        if df - p['d_safe'] < stop_need:
            w, reason = 0.0, 'stop_check'
            if p['use_brake'] and v > 0.05 and df - p['d_safe'] < stop_need - 0.05:
                brake, reason = p['brake_level'], 'brake'      # coasting is not enough
        if df < p['d_brake'] and v > 0.03:
            w = 0.0
            if p['use_brake']:
                brake, reason = p['brake_level'], 'brake'
        if df < p['d_crit']:
            w, reason = 0.0, 'emergency'
            if p['use_brake'] and v > 0.03:
                brake = p['brake_level']

        self.wprev = w
        self.vpred = a * v + b * w + self.dhat     # predicted speed at next sample

        # dead-zone inversion + static friction at standstill
        if w > 1e-3:
            u = w + p['u_dead']
            if v < p['v_stand']:
                u = max(u, p['u_start'])
            u = min(u, p['u_max'])
        else:
            u = 0.0

        self.last = dict(reason=reason, gap=df, vrel=vrel_f, v=v, v_enc=v_enc, vf=vf, u=u, w=w, brake=brake,
                         slack=slack, dhat=self.dhat, solve_ms=solve_ms,
                         gap_ref=p['d_ref'] + p['h_eff'] * v,
                         gap_rear=dr if rear_ok else float('nan'))
        return u, self.last


# ---------------------------------------------------------------------------
#  ROS 2 node
# ---------------------------------------------------------------------------
def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Range
    from std_msgs.msg import Float32, Float32MultiArray

    class MPC2Node(Node):
        def __init__(self):
            super().__init__('mpc2')
            for k, v in DEFAULTS.items():
                self.declare_parameter(k, v)
            self.declare_parameter('front_topic', 'sonar_dist')
            self.declare_parameter('rear_topic', '')          # '' = no rear sensor
            self.declare_parameter('speed_topic', 'encoder_speed_mps')
            self.declare_parameter('sensor_timeout', 0.5)
            # sonar reading minus this = real bumper-to-car gap (sensors sit behind the bumper?)
            self.declare_parameter('sensor_offset', 0.0)
            self.offset = self.get_parameter('sensor_offset').value
            params = {k: self.get_parameter(k).value for k in DEFAULTS}
            params['Np'] = int(params['Np'])
            rear_topic = self.get_parameter('rear_topic').value
            self.timeout = self.get_parameter('sensor_timeout').value

            self.ctrl = PlatoonMPC(params, has_rear=bool(rear_topic))
            self.get_logger().info(
                f"MPC2 started: solver={SOLVER}, "
                f"Ts={params['Ts']}, Np={params['Np']}, rear={'on' if rear_topic else 'off'}, "
                f"u_max={params['u_max']}, headway={self.ctrl.p['h_eff']:.2f} s")

            qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=5)
            self.front = None
            self.front_t = 0.0
            self.front_new = False
            self.rear = None
            self.rear_t = 0.0
            self.rear_new = False
            self.v = 0.0
            self.create_subscription(Range, self.get_parameter('front_topic').value,
                                     self.cb_front, qos)
            if rear_topic:
                self.create_subscription(Range, rear_topic, self.cb_rear, qos)
            self.create_subscription(Float32, self.get_parameter('speed_topic').value,
                                     self.cb_speed, 10)
            self.pub_u = self.create_publisher(Float32, 'motor_throttle', 10)
            self.pub_rev = self.create_publisher(Float32, 'motor_reverse', 10)
            self.pub_dbg = self.create_publisher(Float32MultiArray, 'mpc_debug', 10)
            self.create_timer(params['Ts'], self.tick)
            self.n = 0

        def cb_front(self, m):
            if m.range > 0.0:
                self.front = float(m.range) - self.offset
                self.front_t, self.front_new = time.monotonic(), True

        def cb_rear(self, m):
            if m.range > 0.0:
                self.rear, self.rear_t, self.rear_new = float(m.range), time.monotonic(), True

        def cb_speed(self, m):
            self.v = float(m.data)

        def tick(self):
            now = time.monotonic()
            if self.front is None or now - self.front_t > self.timeout:
                self.publish(0.0)
                if self.n % 10 == 0:
                    self.get_logger().warn('No front distance - holding still')
                self.n += 1
                return
            rear = self.rear if (self.rear is not None and now - self.rear_t < self.timeout) else None
            u, info = self.ctrl.step(self.v, self.front, rear, self.front_new, self.rear_new)
            self.front_new = self.rear_new = False
            self.publish(u, info.get('brake', 0.0))
            dbg = Float32MultiArray()
            dbg.data = [float(info.get(k, float('nan'))) for k in
                        ('gap', 'gap_ref', 'vrel', 'v', 'vf', 'u', 'slack', 'dhat', 'solve_ms', 'gap_rear', 'brake')]
            self.pub_dbg.publish(dbg)
            if self.n % 10 == 0:
                self.get_logger().info(
                    f"gap {info.get('gap', 0):.2f}/{info.get('gap_ref', 0):.2f} m  "
                    f"v {info.get('v', 0):.2f}  vf {info.get('vf', 0):.2f}  u {u:.2f}  "
                    f"{info.get('solve_ms', 0):.1f} ms  {info.get('reason', '')}")
            self.n += 1

        def publish(self, u, brake=0.0):
            self.pub_rev.publish(Float32(data=float(brake)))
            self.pub_u.publish(Float32(data=float(u)))

    # Keep ROS alive on Ctrl+C so that throttle 0 can still be sent
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MPC2Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        node.get_logger().error(f'MPC2 crashed: {e!r}')
    finally:
        try:
            for _ in range(3):
                node.publish(0.0)
                time.sleep(0.02)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
