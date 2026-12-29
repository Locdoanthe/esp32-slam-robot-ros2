#!/usr/bin/env python3
"""
Automatically saves /map from slam_toolbox to maps/<map_name>.pgm + .yaml:
  - Periodically every 8 seconds whenever new map updates arrive
  - Immediately on exit (closing RViz2 or pressing Ctrl+C) using atomic file replacement
No manual map_saver command needed.
"""

from array import array
import atexit
import math
import os
import signal
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid


class AutoMapSaver(Node):
    def __init__(self, maps_dir: str, map_name: str = 'my_map'):
        super().__init__('auto_map_saver')
        self.maps_dir = os.path.abspath(maps_dir)
        self.map_name = map_name
        os.makedirs(self.maps_dir, exist_ok=True)

        self.latest_map = None
        self.dirty = False
        self.save_count = 0
        self.final_saved = False

        # Build fast 256-entry lookup table for OccupancyGrid int8 (-128..127 -> uint8 0..255)
        # ROS 2 nav2_map_server trinary standard (free <= 25 -> 254, occupied >= 65 -> 0, unknown -> 205)
        lut = [205] * 256
        for v in range(0, 26):
            lut[v] = 254
        for v in range(65, 101):
            lut[v] = 0
        self._lut = bytes(lut)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.sub = self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.timer = self.create_timer(8.0, self.on_timer)
        self.get_logger().info(
            f'Auto-Save Map SAN SANG -> tu dong luu vao: {os.path.join(self.maps_dir, self.map_name)}.yaml'
        )

    def on_map(self, msg: OccupancyGrid):
        if msg.info.width > 0 and msg.info.height > 0 and len(msg.data) == msg.info.width * msg.info.height:
            self.latest_map = msg
            self.dirty = True
            # Save the very first valid map right away so maps/my_map.yaml exists immediately
            if self.save_count == 0:
                self.write_map_atomic(reason='ban do dau tien')

    def on_timer(self):
        if self.dirty and self.latest_map is not None:
            self.write_map_atomic(reason='cap nhat dinh ky')

    def save_on_exit(self):
        if self.final_saved:
            return
        self.final_saved = True
        if self.latest_map is not None:
            self.write_map_atomic(reason='THOAT SLAM (ban cuoi)', log_stdout=True)
        else:
            print('[AUTO-SAVE] Chua nhan duoc du lieu /map nao tu slam_toolbox nen chua tao file map.', flush=True)

    def write_map_atomic(self, reason: str = '', log_stdout: bool = False):
        msg = self.latest_map
        if msg is None:
            return

        w = int(msg.info.width)
        h = int(msg.info.height)
        res = float(msg.info.resolution)
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)
        q = msg.info.origin.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        if not math.isfinite(yaw):
            yaw = 0.0

        pgm_filename = f'{self.map_name}.pgm'
        pgm_path = os.path.join(self.maps_dir, pgm_filename)
        yaml_path = os.path.join(self.maps_dir, f'{self.map_name}.yaml')
        pgm_tmp = pgm_path + '.tmp'
        yaml_tmp = yaml_path + '.tmp'

        # Convert signed int8 grid data to unsigned bytes and translate through trinary LUT
        raw_signed = array('b', msg.data)
        mapped_bytes = raw_signed.tobytes().translate(self._lut)

        # Flip vertically: OccupancyGrid row 0 is bottom (min Y), PGM row 0 is top (max Y)
        rows = [mapped_bytes[y * w:(y + 1) * w] for y in range(h - 1, -1, -1)]

        header = f'P5\n{w} {h}\n255\n'.encode('ascii')
        with open(pgm_tmp, 'wb') as f:
            f.write(header)
            for row in rows:
                f.write(row)
            f.flush()
            os.fsync(f.fileno())

        yaml_text = (
            f'image: {pgm_filename}\n'
            f'mode: trinary\n'
            f'resolution: {res:.6g}\n'
            f'origin: [{ox:.6g}, {oy:.6g}, {yaw:.6g}]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.25\n'
        )
        with open(yaml_tmp, 'w', encoding='utf-8') as f:
            f.write(yaml_text)
            f.flush()
            os.fsync(f.fileno())

        os.replace(pgm_tmp, pgm_path)
        os.replace(yaml_tmp, yaml_path)

        self.dirty = False
        self.save_count += 1
        info_line = f'[AUTO-SAVE] Da luu ban do ({reason}): {yaml_path} [{w}x{h} px, {res:.3f} m/px]'
        if log_stdout:
            print(info_line, flush=True)
        else:
            self.get_logger().info(info_line)


def main():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_maps_dir = os.path.join(pkg_dir, 'maps')
    maps_dir = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('--') else default_maps_dir
    map_name = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith('--') else 'my_map'

    rclpy.init()
    node = AutoMapSaver(maps_dir=maps_dir, map_name=map_name)
    atexit.register(node.save_on_exit)

    def handle_sig(signum, _frame):
        node.save_on_exit()
        raise KeyboardInterrupt()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_on_exit()
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
