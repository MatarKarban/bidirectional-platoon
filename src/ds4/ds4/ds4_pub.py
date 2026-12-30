#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32

class JoystickController(Node):
    def __init__(self):
        super().__init__('joystick_controller')
        
        # Subscribe to the /joy topic
        self.subscription = self.create_subscription(
            Joy,
            'joy',
            self.listener_callback,
            10)
        
        # Publisher for Servo (Steering)
        self.servo_publisher = self.create_publisher(
            Float32,
            'leader/servo/angle',
            10)

        # Publisher for Forward (R2)
        self.motor_publisher = self.create_publisher(
            Float32,
            'leader/motor_throttle',
            10)

        # --- NEW: Publisher for Reverse (L2) ---
        self.reverse_publisher = self.create_publisher(
            Float32,
            'leader/motor_reverse',
            10)
        
        self.get_logger().info("Waiting for DualShock 4 (R2=Gas, L2=Reverse)...")

        # Servo control parameters
        self.min_servo_angle = 0
        self.max_servo_angle = 60
        self.current_angle = 30

        # Steering feel (can be changed while driving with "ros2 param set /ds4_pub ...")
        self.declare_parameter('deadzone', 0.08)     # stick movement that is ignored
        self.declare_parameter('expo', 1.0)          # 1.0 = linear, 1.5 = weaker near the centre (old)
        self.declare_parameter('joy_timeout', 0.5)   # s without joystick data -> stop

        # Watchdog: without it the car keeps its last steering and throttle
        # if the joystick data stops.
        self.last_joy = None
        self.lost = False
        self.watchdog = self.create_timer(0.1, self.check_joy)

    def check_joy(self):
        if self.last_joy is None:
            return
        age = (self.get_clock().now() - self.last_joy).nanoseconds * 1e-9
        if age > self.get_parameter('joy_timeout').value:
            if not self.lost:
                self.get_logger().error('No joystick data - throttle 0, wheels straight')
                self.lost = True
            self.servo_publisher.publish(Float32(data=30.0))
            self.motor_publisher.publish(Float32(data=0.0))
            self.reverse_publisher.publish(Float32(data=0.0))

    def listener_callback(self, msg):
        self.last_joy = self.get_clock().now()
        if self.lost:
            self.get_logger().info('Joystick data is back')
            self.lost = False

        # --- 1. SERVO CONTROL (Left Stick L/R) ---
        if len(msg.axes) > 0:
            axis_val = msg.axes[0]
            deadzone = self.get_parameter('deadzone').value
            mid = (self.min_servo_angle + self.max_servo_angle) / 2
            half = (self.max_servo_angle - self.min_servo_angle) / 2

            if abs(axis_val) > deadzone:
                # rescale so steering starts smoothly just outside the deadzone
                x = (abs(axis_val) - deadzone) / (1 - deadzone)
                x = min(x, 1.0) ** self.get_parameter('expo').value
                self.current_angle = mid + half * x * (1 if axis_val > 0 else -1)
            else:
                self.current_angle = mid

            servo_msg = Float32()
            servo_msg.data = float(self.current_angle)
            self.servo_publisher.publish(servo_msg)

        # --- 2. FORWARD MOTOR CONTROL (R2 Trigger - Axis 5) ---
        throttle_fwd = 0.0
        if len(msg.axes) > 5:
            r2_val = msg.axes[5]
            # Map 1.0 (release) -> -1.0 (press) to 0.0 -> 1.0
            throttle_fwd = (1.0 - r2_val) / 2.0
            throttle_fwd = max(0.0, min(throttle_fwd, 1.0))

            motor_msg = Float32()
            motor_msg.data = throttle_fwd
            self.motor_publisher.publish(motor_msg)

        # --- 3. NEW: REVERSE MOTOR CONTROL (L2 Trigger - Axis 2) ---
        throttle_rev = 0.0
        if len(msg.axes) > 2:
            l2_val = msg.axes[2] # Axis 2 is L2
            
            # Same math as R2: Map 1.0 -> -1.0 to 0.0 -> 1.0
            throttle_rev = (1.0 - l2_val) / 2.0
            throttle_rev = max(0.0, min(throttle_rev, 1.0))

            rev_msg = Float32()
            rev_msg.data = throttle_rev
            self.reverse_publisher.publish(rev_msg)

            # Log status at most once per second (was every message, > 100 per second)
            self.get_logger().info(
                f"Steer: {self.current_angle:.1f} | Fwd: {throttle_fwd:.2f} | Rev: {throttle_rev:.2f}",
                throttle_duration_sec=1.0)

def main(args=None):
    rclpy.init(args=args)
    node = JoystickController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()