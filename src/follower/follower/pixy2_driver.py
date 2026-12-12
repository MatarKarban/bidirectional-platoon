#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import spidev
import struct

# Pixy2 packet constants
SYNC_RX = (0xaf, 0xc1)      # response sync (with checksum), little endian 0xc1af
TYPE_GET_BLOCKS = 0x20
TYPE_BLOCKS = 0x21
TYPE_ERROR = 0x03           # e.g. "busy" = no new frame since last request
BLOCK_SIZE = 14             # sig, x, y, w, h, angle (2 bytes each) + index, age (1 byte each)


class Pixy2SpiNode(Node):
    def __init__(self):
        super().__init__('pixy2_driver')

        self.publisher_ = self.create_publisher(Float32, 'servo/angle', 10)

        # Mapping to servo
        self.max_turn_pixy = 315
        self.max_turn_angle = 60
        self.offset_angle = 0

        # Shape filter for the blue rectangle (about 2:1). Tune with --ros-args -p name:=value
        self.declare_parameter('use_shape_filter', True)
        self.declare_parameter('min_ratio', 1.3)
        self.declare_parameter('max_ratio', 3.0)
        self.declare_parameter('min_area', 300)
        # Steering tuning
        self.declare_parameter('x_center', 158.0)     # pixel that means straight ahead
        self.declare_parameter('gain', 1.0)           # 1.0 = same as before
        self.declare_parameter('max_steer', 20.0)     # max degrees away from straight
        self.declare_parameter('lost_timeout', 0.5)   # s without target -> wheels straight
        self.last_seen = self.get_clock().now()
        self.lost_sent = False

        # Statistics, logged every 2 s so you can see why tracking drops out
        self.stats = {'ok': 0, 'no_target': 0, 'busy': 0, 'bad_packet': 0, 'filtered': 0}

        self.spi = spidev.SpiDev()
        try:
            self.spi.open(0, 0)
            self.spi.max_speed_hz = 2000000
            self.spi.mode = 0b11  # Pixy2 uses SPI mode 3 (was 0b00)
            self.get_logger().info("Pixy2 Driver: SPI connected. Scanning for blocks...")
        except Exception as e:
            self.get_logger().error(f"SPI Failed: {e}")
            return

        self.timer = self.create_timer(0.03, self.update)          # ~30 Hz
        self.stats_timer = self.create_timer(2.0, self.log_stats)

    # ---------- SPI protocol ----------

    def read_packet(self, max_tries=200):
        """Read byte by byte until the sync word, then exactly one full packet.
        Returns (type, payload) or (None, None) if nothing valid arrived."""
        prev = 0
        for _ in range(max_tries):
            b = self.spi.readbytes(1)[0]
            if prev == SYNC_RX[0] and b == SYNC_RX[1]:
                ptype, plen, c_lo, c_hi = self.spi.readbytes(4)
                payload = bytes(self.spi.readbytes(plen)) if plen else b''
                if (sum(payload) & 0xffff) != (c_lo | (c_hi << 8)):
                    return None, None          # corrupt packet -> discard
                return ptype, payload
            prev = b
        return None, None                      # no sync found (response not ready / wiring)

    def update(self):
        # GetBlocks: sigmap = 1 (signature 1 only), maxBlocks = 1 (largest block only)
        req = [0xae, 0xc1, TYPE_GET_BLOCKS, 0x02, 0x01, 0x01]
        try:
            self.spi.xfer2(req)
            ptype, payload = self.read_packet()
        except OSError as e:
            self.get_logger().warn(f"SPI error: {e}", throttle_duration_sec=2.0)
            return

        ok = False
        if ptype is None:
            self.stats['bad_packet'] += 1
        elif ptype == TYPE_ERROR:
            self.stats['busy'] += 1
            return                              # no new frame, keep the last command
        elif ptype == TYPE_BLOCKS:
            if len(payload) >= BLOCK_SIZE:
                ok = self.handle_block(payload)
            else:
                self.stats['no_target'] += 1    # Pixy sees nothing with signature 1

        now = self.get_clock().now()
        if ok:
            self.last_seen = now
            self.lost_sent = False
        elif not self.lost_sent and \
                (now - self.last_seen).nanoseconds * 1e-9 > self.get_parameter('lost_timeout').value:
            msg = Float32()
            msg.data = 30.0                     # target lost -> wheels straight
            self.publisher_.publish(msg)
            self.lost_sent = True

    # ---------- Logic ----------

    def handle_block(self, payload):
        sig, x, y, w, h, angle, index, age = struct.unpack_from('<HHHHHhBB', payload, 0)

        if self.get_parameter('use_shape_filter').value and h > 0:
            ratio = w / h
            area = w * h
            if not (self.get_parameter('min_ratio').value <= ratio <= self.get_parameter('max_ratio').value) \
                    or area < self.get_parameter('min_area').value:
                self.stats['filtered'] += 1
                return False

        # degrees the marker is to the right of straight ahead (60 deg over 315 px, as before)
        steer = (x - self.get_parameter('x_center').value) * self.max_turn_angle / self.max_turn_pixy
        steer *= self.get_parameter('gain').value
        lim = self.get_parameter('max_steer').value
        steer = max(-lim, min(lim, steer))

        control_val = 30.0 - steer              # same convention as before: servo = 60 - control_val

        msg = Float32()
        msg.data = float(control_val)
        self.publisher_.publish(msg)
        self.stats['ok'] += 1

        self.get_logger().debug(f"x={x} y={y} w={w} h={h} -> {control_val:.2f}")
        return True

    def log_stats(self):
        self.get_logger().info(
            "ok={ok} no_target={no_target} busy={busy} bad_packet={bad_packet} filtered={filtered}"
            .format(**self.stats))
        for k in self.stats:
            self.stats[k] = 0


def main(args=None):
    rclpy.init(args=args)
    node = Pixy2SpiNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()