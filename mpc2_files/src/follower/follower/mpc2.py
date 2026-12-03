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

Solver: OSQP (installed together with cvxpy). Falls back to SciPy SLSQP.

The controller core (class PlatoonMPC) does not need ROS, so it can be
tested offline with sim_mpc2.py.
"""
import math
import time

import numpy as np

try:
    import osqp
    from scipy import sparse
    HAVE_OSQP = True
except ImportError:          # fallback, slower
    HAVE_OSQP = False
from scipy.linalg import expm
from scipy.optimize import minimize


# ---------------------------------------------------------------------------
#  Default parameters (estimates - replace with your step-test results)
# ---------------------------------------------------------------------------
DEFAULTS = dict(
    # model (throttle u = value on <car>/motor_throttle, 0..1)
    K=2.5,               # steady-state speed per unit throttle above dead zone [m/s]
    tau=0.35,            # time constant when driving [s]
    u_dead=0.20,         # throttle below which the car does not move (rolling)
    u_start=0.30,        # minimum throttle to start from standstill (static friction)
    u_max=0.48,          # max throttle sent (keep = max_throttle used for the leader margin)
    # MPC
    Ts=0.10,             # sample time [s]
    Np=20,               # horizon (2.0 s)
    d_ref=0.30,          # desired gap at standstill [m]
    h=0.40,              # time headway [s]: desired gap = d_ref + h*v_front
    d_safe=0.15,         # minimum gap (soft constraint) [m]
    d_crit=0.08,         # emergency stop [m]
    q=200.0,             # gap error weight (front and rear equal)
    wv=10.0,             # velocity difference weight
    hp=0.5,              # velocity asymmetry (SPAV)
    rho=2.0,             # throttle deviation from steady state
    sig=50.0,            # throttle change weight
    dw_max=0.08,         # max throttle increase per sample (decrease is free)
    mu_f=1e5,            # slack weight front
    mu_r=1e3,            # slack weight rear
    Ld=0.3,              # disturbance estimator gain
    d_max=0.30,          # limit of disturbance estimate [m/s per sample]
    # estimation
    sens_sigma=0.015,    # sonar noise std [m]
    kf_q_vrel=1.0,       # process noise for relative velocity
    gate=0.30,           # reject sonar jumps larger than this [m]
    v_stand=0.05,        # below this speed the car is considered standing [m/s]
)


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

    def _build_qp_structure(self):
        """Constant matrices: cost rows M with weights W, constraint matrix A."""
        p, Np, hr = self.p, self.Np, self.has_rear
        I, Z = np.eye(Np), np.zeros((Np, Np))
        self.D = I - np.eye(Np, k=-1)
        rows, w = [], []

        def add(Mr, weight):
            rows.append(Mr)
            w.append(np.full(Np, weight))
        add(np.hstack([-self.Spu, Z, Z]), p['q'])                                  # front gap
        add(np.hstack([-self.Svu, Z, Z]), p['wv'] * (1 + p['hp'] * hr))            # front vel
        if hr:
            add(np.hstack([self.Spu, Z, Z]), p['q'])                                # rear gap
            add(np.hstack([self.Svu, Z, Z]), p['wv'] * (1 - p['hp']))              # rear vel
        add(np.hstack([I, Z, Z]), p['rho'])                                         # throttle
        add(np.hstack([self.D, Z, Z]), p['sig'])                                    # rate
        add(np.hstack([Z, I, Z]), p['mu_f'])                                        # slack f
        add(np.hstack([Z, Z, I]), p['mu_r'])                                        # slack r
        self.Mc = np.vstack(rows)
        self.Wc = np.concatenate(w)
        H = 2 * self.Mc.T @ (self.Wc[:, None] * self.Mc)
        self.H = (H + H.T) / 2

        A = [np.hstack([self.Spu, -I, Z])]                       # front gap constraint
        if hr:
            A.append(np.hstack([-self.Spu, Z, -I]))              # rear gap constraint
        A.append(np.hstack([self.D, Z, Z]))                      # throttle increase
        A.append(np.eye(3 * Np))                                 # bounds
        self.A = np.vstack(A)
        self.osqp = None
        if HAVE_OSQP:
            self.osqp = osqp.OSQP()
            n_con = self.A.shape[0]
            self.osqp.setup(P=sparse.triu(sparse.csc_matrix(self.H), format='csc'),
                            q=np.zeros(3 * Np), A=sparse.csc_matrix(self.A),
                            l=-1e20 * np.ones(n_con), u=1e20 * np.ones(n_con),
                            verbose=False, eps_abs=1e-5, eps_rel=1e-5, max_iter=4000)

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

        if self.vpred is not None:
            self.dhat += p['Ld'] * (v - self.vpred)
            self.dhat = float(np.clip(self.dhat, -p['d_max'], p['d_max']))

        df, vrel_f = self.kf_f.x
        vf = max(v + vrel_f, 0.0)
        if rear_ok:
            dr, vrel_r = self.kf_r.x
            vr = max(v - vrel_r, 0.0)
        else:
            # no rear data: assume the car behind sits at its target gap, same speed
            dr, vr = p['d_ref'] + p['h'] * v, v

        # --- QP vectors ---
        x0 = np.array([0.0, v, self.dhat])
        pfree = self.Spx @ x0
        vfree = self.Svx @ x0
        a, b = self.Ad[1, 1], self.Bd[1]
        wss = float(np.clip((vf * (1 - a) - self.dhat) / b, 0.0, wmax))
        e1 = np.zeros(Np)
        e1[0] = self.wprev
        t = self.t

        c = [p['d_ref'] + p['h'] * vf - df - vf * t + pfree,     # front gap
             vfree - vf]                                          # front vel
        if self.has_rear:
            c += [p['d_ref'] + p['h'] * v - dr - pfree + vr * t,  # rear gap
                  vr - vfree]                                     # rear vel
        c += [np.full(Np, wss), e1, np.zeros(Np), np.zeros(Np)]
        c = np.concatenate(c)
        f = -2 * self.Mc.T @ (self.Wc * c)

        INF = np.inf
        u_list, l_list = [df + vf * t - pfree - p['d_safe']], [np.full(Np, -INF)]
        if self.has_rear:
            if rear_ok:
                u_list.append(dr + pfree - vr * t - p['d_safe'])
            else:
                u_list.append(np.full(Np, INF))
            l_list.append(np.full(Np, -INF))
        u_list.append(p['dw_max'] + e1)
        l_list.append(np.full(Np, -INF))
        ub_slack_r = INF if self.has_rear else 0.0
        u_list.append(np.concatenate([np.full(Np, wmax), np.full(Np, INF), np.full(Np, ub_slack_r)]))
        l_list.append(np.zeros(3 * Np))
        uu, ll = np.concatenate(u_list), np.concatenate(l_list)

        # --- solve ---
        t0 = time.perf_counter()
        z, ok = self._solve(f, ll, uu)
        solve_ms = 1000 * (time.perf_counter() - t0)

        if ok:
            w = float(np.clip(z[0], 0.0, wmax))
            slack = float(max(z[Np:].max(), 0.0))
        else:
            w, slack = 0.0, float('nan')

        reason = 'ok' if ok else 'qp_failed'
        if df < p['d_crit']:
            w, reason = 0.0, 'emergency'

        self.wprev = w
        self.vpred = a * v + b * w + self.dhat

        # dead-zone inversion + static friction at standstill
        if w > 1e-3:
            u = w + p['u_dead']
            if v < p['v_stand']:
                u = max(u, p['u_start'])
            u = min(u, p['u_max'])
        else:
            u = 0.0

        self.last = dict(reason=reason, gap=df, vrel=vrel_f, v=v, vf=vf, u=u, w=w,
                         slack=slack, dhat=self.dhat, solve_ms=solve_ms,
                         gap_ref=p['d_ref'] + p['h'] * vf,
                         gap_rear=dr if rear_ok else float('nan'))
        return u, self.last

    def _solve(self, f, ll, uu):
        if self.osqp is not None:
            self.osqp.update(q=f, l=np.clip(ll, -1e20, 1e20), u=np.clip(uu, -1e20, 1e20))
            res = self.osqp.solve()
            status = str(res.info.status).lower()
            ok = ('solved' in status) and res.x is not None and np.all(np.isfinite(res.x))
            return (res.x if ok else None), ok
        # SciPy fallback
        Np = self.Np
        finite_u = np.isfinite(uu)
        finite_l = np.isfinite(ll)
        z0 = np.zeros(3 * Np)
        z0[:Np] = min(self.wprev, uu[-3 * Np])
        viol = np.maximum(self.A @ z0 - uu, 0)
        z0[Np:2 * Np] += viol[:Np] + 1e-3
        if self.has_rear:
            z0[2 * Np:] += viol[Np:2 * Np] + 1e-3
        A = self.A
        cons = [dict(type='ineq', fun=lambda z: (uu - A @ z)[finite_u], jac=lambda z: -A[finite_u]),
                dict(type='ineq', fun=lambda z: (A @ z - ll)[finite_l], jac=lambda z: A[finite_l])]
        r = minimize(lambda z: 0.5 * z @ self.H @ z + f @ z, z0, jac=lambda z: self.H @ z + f,
                     constraints=cons, method='SLSQP', options=dict(maxiter=200, ftol=1e-9))
        ok = bool(np.all(np.isfinite(r.x))) and np.all(A @ r.x <= uu + 1e-3) and np.all(A @ r.x >= ll - 1e-3)
        return r.x, ok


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
            params = {k: self.get_parameter(k).value for k in DEFAULTS}
            params['Np'] = int(params['Np'])
            rear_topic = self.get_parameter('rear_topic').value
            self.timeout = self.get_parameter('sensor_timeout').value

            self.ctrl = PlatoonMPC(params, has_rear=bool(rear_topic))
            self.get_logger().info(
                f"MPC2 started: solver={'OSQP' if HAVE_OSQP else 'SciPy'}, "
                f"Ts={params['Ts']}, Np={params['Np']}, rear={'on' if rear_topic else 'off'}, "
                f"u_max={params['u_max']}")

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
            self.pub_dbg = self.create_publisher(Float32MultiArray, 'mpc_debug', 10)
            self.create_timer(params['Ts'], self.tick)
            self.n = 0

        def cb_front(self, m):
            if m.range > 0.0:
                self.front, self.front_t, self.front_new = float(m.range), time.monotonic(), True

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
            self.publish(u)
            dbg = Float32MultiArray()
            dbg.data = [float(info.get(k, float('nan'))) for k in
                        ('gap', 'gap_ref', 'vrel', 'v', 'vf', 'u', 'slack', 'dhat', 'solve_ms', 'gap_rear')]
            self.pub_dbg.publish(dbg)
            if self.n % 10 == 0:
                self.get_logger().info(
                    f"gap {info.get('gap', 0):.2f}/{info.get('gap_ref', 0):.2f} m  "
                    f"v {info.get('v', 0):.2f}  vf {info.get('vf', 0):.2f}  u {u:.2f}  "
                    f"{info.get('solve_ms', 0):.1f} ms  {info.get('reason', '')}")
            self.n += 1

        def publish(self, u):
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
