#!/usr/bin/env python3
"""
step_test.py - throttle step-response test for one RC car (ROS 2, Python).

Sends:  neutral (pre) -> throttle step u (t_on) -> neutral/coast (t_off)
Logs:   time, throttle, encoder speed, encoder ticks, front sonar distance
        to a CSV file that identify_vehicle.m reads.

Run on the car (no colcon build needed), with these nodes running first:
    ros2 run follower motor_driver --ros-args -r __ns:=/follower1
    ros2 run follower speed        --ros-args -r __ns:=/follower1
    ros2 run follower distance3    --ros-args -r __ns:=/follower1
Do NOT run the mpc / controller node at the same time.

Example (kick at 0.55 to get rolling, then hold 0.42):
    python3 step_test.py --car follower1 --kick 0.55 --u 0.42
"""
import argparse
import csv
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Range
from std_msgs.msg import Float32, Int32


def num(x):
    return 'NaN' if math.isnan(x) else f'{x:.4f}'


class StepTest(Node):
    def __init__(self, a):
        super().__init__('step_test')
        self.a = a
        car = a.car
        self.pub = self.create_publisher(Float32, f'{car}/motor_throttle', 10)
        self.create_subscription(Float32, f'{car}/encoder_speed_mps', self.cb_speed, 10)
        self.create_subscription(Int32, f'{car}/encoder_ticks', self.cb_ticks, 10)
        if not a.no_sonar:
            self.create_subscription(Range, f'{car}/{a.sonar_topic}', self.cb_sonar, 10)

        self.v = float('nan')
        self.ticks = -1
        self.dist = float('nan')
        self.dist_stamp = 0.0
        self.u = 0.0
        self.rows = []
        self.done = False
        self.close_count = 0
        self.aborted = ''
        self.t0 = time.monotonic()
        self.timer = self.create_timer(1.0 / a.rate, self.step)
        self.get_logger().info(
            f'Step test on {car}: u={a.u}, pre={a.pre}s, on={a.t_on}s, off={a.t_off}s')

    # ---- callbacks ----
    def cb_speed(self, m):
        self.v = m.data

    def cb_ticks(self, m):
        self.ticks = m.data

    def cb_sonar(self, m):
        self.dist = m.range
        self.dist_stamp = time.monotonic()

    # ---- main loop ----
    def step(self):
        t = time.monotonic() - self.t0
        a = self.a
        if t < a.pre:
            u = 0.0
        elif t < a.pre + a.kick_time and a.kick > 0:
            u = a.kick                  # short kick to break static friction
        elif t < a.pre + a.t_on:
            u = a.u
        else:
            u = 0.0

        # Safety: cut throttle if too close to the wall (two readings in a row,
        # so that a single false echo does not stop the test)
        close = not a.no_sonar and not math.isnan(self.dist) and self.dist < a.stop_dist
        self.close_count = self.close_count + 1 if close else 0
        if self.close_count >= 2 and u > 0:
            u = 0.0
            if not self.aborted:
                self.aborted = f'stop_dist reached at t={t:.2f}s'
                self.get_logger().warn('Too close to the wall - throttle cut!')

        self.u = u
        self.pub.publish(Float32(data=float(u)))

        sonar_age = time.monotonic() - self.dist_stamp
        dist = self.dist if sonar_age < 0.3 else float('nan')
        self.rows.append([f'{t:.4f}', f'{u:.3f}', num(self.v), self.ticks, num(dist)])

        if t > a.pre + a.t_on + a.t_off:
            self.done = True

    def stop_motor(self):
        for _ in range(5):
            self.pub.publish(Float32(data=0.0))
            time.sleep(0.02)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--car', default='follower1', help='leader / follower1 / follower2')
    p.add_argument('--u', type=float, required=True, help='throttle step (0..1)')
    p.add_argument('--pre', type=float, default=1.0, help='neutral time before step [s]')
    p.add_argument('--t_on', type=float, default=3.5, help='throttle-on time incl. kick [s]')
    p.add_argument('--t_off', type=float, default=2.5, help='coast time after step [s]')
    p.add_argument('--kick', type=float, default=0.0,
                   help='throttle for the first kick_time seconds (breaks static friction)')
    p.add_argument('--kick_time', type=float, default=0.6, help='kick duration [s]')
    p.add_argument('--rate', type=float, default=50.0, help='log/command rate [Hz]')
    p.add_argument('--stop_dist', type=float, default=0.60, help='safety stop [m]')
    p.add_argument('--no_sonar', action='store_true', help='car has no front sonar')
    p.add_argument('--sonar_topic', default='sonar_center',
                   help="sonar topic: 'sonar_center' (centre sensor only) or 'sonar_dist' (min of 3)")
    p.add_argument('--out', default='', help='CSV file name')
    a = p.parse_args()

    if not a.out:
        os.makedirs('step_data', exist_ok=True)
        a.out = os.path.join('step_data', f'{a.car}_u{a.u:.2f}_{time.strftime("%H%M%S")}.csv')

    # Keep ROS alive on Ctrl+C so we can still send throttle = 0
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = StepTest(a)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        node.aborted = 'stopped with Ctrl+C'
    finally:
        node.stop_motor()
        with open(a.out, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'u', 'v_enc', 'ticks', 'dist'])
            w.writerows(node.rows)
        print(f'Saved {len(node.rows)} rows to {a.out}')
        if node.aborted:
            print('NOTE:', node.aborted)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
