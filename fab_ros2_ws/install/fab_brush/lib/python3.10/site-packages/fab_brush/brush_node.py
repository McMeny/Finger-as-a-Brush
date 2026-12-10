"""
ROS 2 node: receives the finger brush from Windows and publishes it.

brush_bridge.py (running on Windows with the webcam + ESP32) sends one UDP
message per brush point. This node turns them into topics:

    /brush/point     geometry_msgs/PointStamped   brush position while touching (paper, m)
    /brush/raw_path  nav_msgs/Path                the finished stroke as drawn (paper, m)
    /brush/path      nav_msgs/Path                the finished stroke, car-ready
                                                  (smoothed, scaled, starts at the car)

A stroke is "finished" when the finger lifts (FSR drops below threshold).

Run:
    ros2 run fab_brush brush_node
    ros2 run fab_brush brush_node --ros-args -p size:=2.0 -p port:=5005

The node prints the IP address to give brush_bridge.py (--host).
"""

import json
import socket
import subprocess

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from fab_brush.path_builder import build_car_path, describe


def wsl_ip():
    try:
        return subprocess.run(['hostname', '-I'], capture_output=True, text=True,
                              timeout=2).stdout.split()[0]
    except Exception:
        return '<this machine\'s IP>'


class BrushNode(Node):
    def __init__(self):
        super().__init__('brush_node')
        self.port = self.declare_parameter('port', 5005).value
        self.size = self.declare_parameter('size', 1.5).value
        self.smooth = self.declare_parameter('smooth', 0.25).value
        self.min_points = self.declare_parameter('min_points', 15).value
        self.frame = self.declare_parameter('frame_id', 'world').value

        self.pub_point = self.create_publisher(PointStamped, '/brush/point', 10)
        self.pub_raw = self.create_publisher(Path, '/brush/raw_path', 1)
        self.pub_path = self.create_publisher(Path, '/brush/path', 1)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', self.port))
        self.sock.setblocking(False)

        self.stroke = []        # points of the stroke being drawn
        self.stroke_id = None
        self.create_timer(0.005, self.poll)

        self.get_logger().info(
            f'Listening on UDP port {self.port}. On Windows run:\n'
            f'    python brush_bridge.py --host {wsl_ip()} --port {self.port}')

    def poll(self):
        while True:
            try:
                raw, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                return
            try:
                msg = json.loads(raw)
            except ValueError:
                continue
            if msg.get('type') == 'point':
                self.on_point(msg)
            elif msg.get('type') == 'stroke_end':
                self.on_stroke_end()

    def on_point(self, msg):
        if msg['stroke'] != self.stroke_id:      # missed a stroke_end: start fresh
            self.stroke, self.stroke_id = [], msg['stroke']
        self.stroke.append((msg['x'], msg['y']))
        p = PointStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = self.frame
        p.point.x, p.point.y = float(msg['x']), float(msg['y'])
        self.pub_point.publish(p)

    def on_stroke_end(self):
        stroke, self.stroke, self.stroke_id = self.stroke, [], None
        if len(stroke) < self.min_points:
            if stroke:
                self.get_logger().info(f'Ignored a short stroke ({len(stroke)} points).')
            return
        raw = np.array(stroke)
        try:
            path, info = build_car_path(raw, size=self.size, smooth=self.smooth)
        except ValueError as e:
            self.get_logger().warn(f'Could not build a path: {e}')
            return
        self.pub_raw.publish(self.to_path_msg(raw))
        self.pub_path.publish(self.to_path_msg(path))
        log = self.get_logger().info if info['drivable'] else self.get_logger().warn
        log(f'Stroke of {len(raw)} points -> /brush/path: {describe(info)}')

    def to_path_msg(self, pts):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        for x, y in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        return msg


def main():
    rclpy.init()
    node = BrushNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
