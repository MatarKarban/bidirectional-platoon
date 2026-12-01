import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from sensor_msgs.msg import Range
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import numpy as np
import cvxpy as cp

class MPCFollowerQP:
    """
    QP-based MPC follower controller.
    """
    def __init__(self,
                 dt=0.01,       # Time step
                 horizon=10,    # Prediction horizon
                 tau_act=0.08,  # Motor time constant
                 Qd=200.0,     # Distance error cost
                 Ru=5000.0,     # Control effort cost
                 Rdu=500.0,     # Change in control cost
                 u_min=-1.0,    
                 u_max=1.0,
                 safety_distance=0.10,   
                 desired_distance=0.25,  
                 solver=cp.OSQP,
                 verbose=False):

        # Store parameters
        self.dt = float(dt)
        self.N = int(horizon)
        self.tau = float(tau_act)
        self.Qd = float(Qd)
        self.Ru = float(Ru)
        self.Rdu = float(Rdu)
        self.u_min = float(u_min)
        self.u_max = float(u_max)
        self.safety_distance = float(safety_distance)
        self.desired_distance = float(desired_distance)
        self.solver = solver
        self.verbose = bool(verbose)

        # Build discrete system matrices
        dt = self.dt
        # State: [pos, vel, a_act]
        A = np.array([
            [1.0, dt, 0.5 * dt**2],
            [0.0, 1.0, dt],
            [0.0, 0.0, 1.0 - dt / self.tau]
        ])
        B = np.array([[0.0], [0.0], [dt / self.tau]])

        self.A = A
        self.B = B

        # Precompute prediction matrices
        nx = 3
        N = self.N
        Sx = np.zeros((nx*N, nx))
        Su = np.zeros((nx*N, N))

        A_pow = np.eye(nx)
        for k in range(N):
            A_pow = A @ A_pow
            Sx[k*nx:(k+1)*nx, :] = A_pow
            for j in range(k + 1):
                Aj = np.linalg.matrix_power(A, k - j)
                Su[k*nx:(k+1)*nx, j] = (Aj @ B).flatten()

        pos_rows = [i * nx for i in range(N)]
        self.Px_pos = Sx[pos_rows, :]
        self.Pu_pos = Su[pos_rows, :]
        self.time_steps = np.array([(k+1) * dt for k in range(N)])

        # --- Build CVXPY Problem ---
        self.U = cp.Variable(N)
        self.x0 = cp.Parameter(nx)
        self.leader_pos0 = cp.Parameter() 
        self.v_leader = cp.Parameter() 
        self.a_leader = cp.Parameter() 
        self.u_prev = cp.Parameter()   

        pos_pred = self.Px_pos @ self.x0 + self.Pu_pos @ self.U
        
        # FIXED: This prediction model relies heavily on v_leader.
        # By passing Throttle into v_leader, this term (v * t) becomes large immediately.
        leader_vec = (self.leader_pos0 + 
                      self.v_leader * self.time_steps + 
                      0.5 * self.a_leader * cp.square(self.time_steps))
        
        dist = leader_vec - pos_pred

        # Cost Functions
        err = dist - self.desired_distance
        cost_dist = self.Qd * cp.sum_squares(err)
        cost_u = self.Ru * cp.sum_squares(self.U)
        Du = cp.hstack([self.U[0] - self.u_prev, self.U[1:] - self.U[:-1]])
        cost_du = self.Rdu * cp.sum_squares(Du)

        cost = cost_dist + cost_u + cost_du

        # Constraints
        constraints = [
            dist >= self.safety_distance,
            self.U >= self.u_min,
            self.U <= self.u_max
        ]

        self.problem = cp.Problem(cp.Minimize(cost), constraints)
        self.U_warm = np.zeros(self.N)

    def compute_control(self, x_follower, d_meas, v_follower, leader_throttle, 
                        d_prev=None, u_prev_cmd=0.0):
        pos_f, vel_f, a_act_f = x_follower
        local_x0 = [0.0, vel_f, a_act_f]
        leader_pos0_val = d_meas

        # 1. Calculate Estimated Speed from Sensors
        if d_prev is not None:
            d_dot = (d_meas - d_prev) / max(self.dt, 1e-9)
        else:
            d_dot = 0.0
        
        v_lead_estimated = d_dot + float(v_follower)

        # 2. Treat Leader Throttle as Feedforward Velocity
        # Assumption: 1.0 Throttle ~= 1.0 m/s (Adjust scale if needed)
        # This handles the "Start from Stop" case where v_lead_estimated is 0.
        v_lead_feedforward = float(leader_throttle) * 0.1 

        # 3. Fuse Signals: Take the max to ensure responsiveness
        # If sensors say 0 but throttle says GO, we GO.
        final_v_lead = max(v_lead_estimated, v_lead_feedforward)

        self.x0.value = np.array(local_x0, dtype=float)
        self.leader_pos0.value = float(leader_pos0_val)
        
        # FIXED: Pass calculated velocity here
        self.v_leader.value = float(final_v_lead)
        # FIXED: Zero out acceleration to keep prediction linear and robust
        self.a_leader.value = 0.0 
        
        self.u_prev.value = float(u_prev_cmd)

        self.U.value = self.U_warm

        try:
            self.problem.solve(solver=self.solver, verbose=self.verbose, warm_start=True, osqp_param={'verbose': 0})
        except Exception:
            return float(np.clip(-1.5 * (self.desired_distance - d_meas), self.u_min, self.u_max))

        if self.problem.status not in [cp.OPTIMAL, cp.OPTIMAL_INACCURATE]:
             return float(np.clip(-1.5 * (self.desired_distance - d_meas), self.u_min, self.u_max))

        Uopt = np.array(self.U.value).flatten()
        self.U_warm = np.concatenate((Uopt[1:], [Uopt[-1]]))
        
        return float(Uopt[0])

class PlatoonMPCNode(Node):
    def __init__(self):
        super().__init__('platoon_mpc_node')

        # --- Parameters ---
        self.declare_parameter('dt', 0.05)
        self.declare_parameter('throttle_offset', 0.0)
        self.declare_parameter('friction_deadband', 0.35) 

        self.dt = self.get_parameter('dt').value
        self.throttle_offset = self.get_parameter('throttle_offset').value
        self.friction_deadband = self.get_parameter('friction_deadband').value
        
        self.declare_parameter('max_throttle', 0.50)
        self.declare_parameter('start_throttle_max', 0.60)
        self.max_throttle = self.get_parameter('max_throttle').value
        self.start_throttle_max = self.get_parameter('start_throttle_max').value

        # --- MPC Controller ---
        self.mpc = MPCFollowerQP(
            dt=self.dt,
            horizon=20,
            verbose=False
        )

        # --- State Variables ---
        self.leader_throttle = 0.0
        self.current_distance = 0.0
        self.current_velocity = 0.0
        self.prev_distance = None
        self.prev_u_cmd = 0.0
        self.current_accel_estimate = 0.0
        
        self.last_dist_time = self.get_clock().now()

        # --- Subscribers ---
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )      

        self.sub_dist = self.create_subscription(
            Range, 'sonar_dist', self.distance_callback, sensor_qos)

        self.declare_parameter('front_car', 'leader')
        front_topic = '/' + self.get_parameter('front_car').value + '/motor_throttle'   #NY ALEX
        self.get_logger().info(f'Following {front_topic}')
        self.sub_leader_u = self.create_subscription(
            Float32, front_topic, self.leader_throttle_callback, 10)
        
        self.sub_odom = self.create_subscription(
            Float32, 'encoder_speed_mps', self.odom_callback, 10)

        # --- Publishers ---
        self.pub_throttle = self.create_publisher(Float32, 'motor_throttle', 10)

        # --- Control Loop ---
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("Platoon MPC Node Started")

    def leader_throttle_callback(self, msg):
        self.leader_throttle = msg.data

    def distance_callback(self, msg):
        self.prev_distance = self.current_distance
        self.current_distance = msg.range
        self.last_dist_time = self.get_clock().now()

    def odom_callback(self, msg):
        self.current_velocity = msg.data

    def control_loop(self):
        now = self.get_clock().now()
        time_since_dist = (now - self.last_dist_time).nanoseconds / 1e9
        
        if time_since_dist > 0.5:
            self.stop_vehicle()
            return

        # 1. Estimate State
        tau = self.mpc.tau
        self.current_accel_estimate += (self.dt / tau) * (self.prev_u_cmd - self.current_accel_estimate)
        x_follower = [0.0, self.current_velocity, self.current_accel_estimate]

        # 2. Compute MPC Control
        u_cmd = self.mpc.compute_control(
            x_follower=x_follower,
            d_meas=self.current_distance,
            v_follower=self.current_velocity,
            leader_throttle=self.leader_throttle,
            d_prev=self.prev_distance,
            u_prev_cmd=self.prev_u_cmd
        )

        # 3. Apply Deadband 
        compensated_cmd = 0.0
        if not (self.current_velocity == 0.0):
            compensated_cmd = min(u_cmd, self.max_throttle) 
        elif u_cmd > 0.01:
            compensated_cmd = u_cmd + self.friction_deadband
            compensated_cmd = min(self.start_throttle_max, compensated_cmd)    
        else:
            # Coasting (No brakes) - Set to Neutral
            compensated_cmd = 0.0

          # 4. Apply Offset (Assuming 0.0 is neutral)
        final_cmd = compensated_cmd + self.throttle_offset
        cmd_out = float(np.clip(final_cmd, 0.0, self.mpc.u_max))

        # Publish
        msg = Float32()
        msg.data = cmd_out
        self.pub_throttle.publish(msg)
        
        # 5. Update History
        self.prev_u_cmd = u_cmd

    def stop_vehicle(self):
        msg = Float32()
        msg.data = 0.0 
        self.pub_throttle.publish(msg)
        
def main(args=None):
    rclpy.init(args=args)
    node = PlatoonMPCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_vehicle()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()