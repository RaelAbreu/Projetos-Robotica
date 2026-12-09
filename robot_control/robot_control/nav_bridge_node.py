#!/usr/bin/env python3
"""Ponte entre Nav2 (/cmd_vel, /odom) e diff_drive_controller, com:
1) Controle dinamico de velocidade via /speed_limit conforme distancia livre no LiDAR.
2) Modo 'Parar e Observar' para obstaculos moveis detectados via LaserScan + /odom."""
from collections import deque
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class NavBridgeNode(Node):
    def __init__(self):
        super().__init__('nav_bridge')
        self.declare_parameter('cmd_vel_in', '/cmd_vel')
        self.declare_parameter('cmd_vel_out', '/diff_drive_controller/cmd_vel_unstamped')
        self.declare_parameter('odom_in', '/diff_drive_controller/odom')
        self.declare_parameter('odom_out', '/odom')
        self.declare_parameter('scan_topic', '/lidar/scan')
        self.declare_parameter('speed_limit_topic', '/speed_limit')
        self.declare_parameter('enable_lidar_safety', True)
        self.declare_parameter('stop_distance_m', 0.24)
        self.declare_parameter('front_half_angle_deg', 22.0)

        # Velocidade dinamica via /speed_limit do Nav2
        self.declare_parameter('enable_dynamic_speed', True)
        self.declare_parameter('max_cruise_speed_mps', 0.85)
        self.declare_parameter('min_cautious_speed_mps', 0.40)
        self.declare_parameter('speed_open_dist_m', 1.85)
        self.declare_parameter('speed_close_dist_m', 0.70)

        # Modo "Parar e Observar" (obstaculos moveis)
        self.declare_parameter('enable_moving_yield', True)
        self.declare_parameter('yield_detect_range_m', 1.35)
        self.declare_parameter('yield_clear_range_m', 1.40)
        self.declare_parameter('yield_half_angle_deg', 42.0)
        self.declare_parameter('motion_displacement_m', 0.11)
        self.declare_parameter('motion_min_rays', 3)
        self.declare_parameter('yield_min_sec', 1.0)
        self.declare_parameter('yield_max_sec', 3.0)
        self.declare_parameter('yield_cooldown_sec', 2.0)
        self.declare_parameter('post_yield_cautious_sec', 2.5)

        cmd_in = str(self.get_parameter('cmd_vel_in').value)
        cmd_out = str(self.get_parameter('cmd_vel_out').value)
        odom_in = str(self.get_parameter('odom_in').value)
        odom_out = str(self.get_parameter('odom_out').value)
        scan_topic = str(self.get_parameter('scan_topic').value)
        speed_limit_topic = str(self.get_parameter('speed_limit_topic').value)

        self.enable_safety = bool(self.get_parameter('enable_lidar_safety').value)
        self.stop_dist = float(self.get_parameter('stop_distance_m').value)
        self.front_half_rad = math.radians(
            float(self.get_parameter('front_half_angle_deg').value)
        )

        self.enable_dyn_speed = bool(self.get_parameter('enable_dynamic_speed').value)
        self.max_cruise = float(self.get_parameter('max_cruise_speed_mps').value)
        self.min_cautious = float(self.get_parameter('min_cautious_speed_mps').value)
        self.open_dist = float(self.get_parameter('speed_open_dist_m').value)
        self.close_dist = float(self.get_parameter('speed_close_dist_m').value)

        self.enable_yield = bool(self.get_parameter('enable_moving_yield').value)
        self.yield_detect_range = float(self.get_parameter('yield_detect_range_m').value)
        self.yield_clear_range = float(self.get_parameter('yield_clear_range_m').value)
        self.yield_half_rad = math.radians(
            float(self.get_parameter('yield_half_angle_deg').value)
        )
        self.motion_disp_sq = float(self.get_parameter('motion_displacement_m').value) ** 2
        self.motion_min_rays = int(self.get_parameter('motion_min_rays').value)
        self.yield_min_sec = float(self.get_parameter('yield_min_sec').value)
        self.yield_max_sec = float(self.get_parameter('yield_max_sec').value)
        self.yield_cooldown_sec = float(self.get_parameter('yield_cooldown_sec').value)
        self.post_yield_cautious_sec = float(
            self.get_parameter('post_yield_cautious_sec').value
        )

        self.odom_pose = None
        self.odom_wz = 0.0
        self.scan_history = deque(maxlen=15)
        self.min_bumper_dist = float('inf')
        self.min_yield_dist = float('inf')

        self.yielding = False
        self.yield_start = 0.0
        self.yield_cooldown_until = 0.0
        self.cautious_until = 0.0
        self.last_speed_limit_sent = None
        self.last_speed_limit_time = 0.0

        self.cmd_pub = self.create_publisher(Twist, cmd_out, 10)
        self.odom_pub = self.create_publisher(Odometry, odom_out, 10)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, speed_limit_topic, 10)
        self.create_subscription(Twist, cmd_in, self.on_cmd_vel, 10)
        self.create_subscription(Odometry, odom_in, self.on_odom, 10)
        if self.enable_safety or self.enable_yield or self.enable_dyn_speed:
            self.create_subscription(LaserScan, scan_topic, self.on_scan, 10)

        self.get_logger().info(
            f'NavBridge ativo: {cmd_in} -> {cmd_out} | '
            f'vel_dinamica={self.enable_dyn_speed} ({self.min_cautious}..{self.max_cruise} m/s) | '
            f'parar_e_observar={self.enable_yield} ({self.yield_detect_range}m)'
        )

    def on_odom(self, msg: Odometry):
        self.odom_pub.publish(msg)
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_pose = (float(p.x), float(p.y), yaw)
        self.odom_wz = abs(float(msg.twist.twist.angular.z))

    def publish_dynamic_speed(self, now: float, yield_best: float):
        if not self.enable_dyn_speed:
            return
        if now < self.cautious_until:
            target = self.min_cautious
        elif yield_best >= self.open_dist:
            target = self.max_cruise
        elif yield_best <= self.close_dist:
            target = self.min_cautious
        else:
            ratio = (yield_best - self.close_dist) / max(1e-3, self.open_dist - self.close_dist)
            target = self.min_cautious + ratio * (self.max_cruise - self.min_cautious)

        if (self.last_speed_limit_sent is None
                or abs(target - self.last_speed_limit_sent) >= 0.08
                or (now - self.last_speed_limit_time) >= 0.5):
            msg = SpeedLimit()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.percentage = False
            msg.speed_limit = float(target)
            self.speed_limit_pub.publish(msg)
            self.last_speed_limit_sent = target
            self.last_speed_limit_time = now

    def on_scan(self, msg: LaserScan):
        stamp_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = stamp_t if stamp_t > 0.0 else time.monotonic()
        bumper_best = float('inf')
        yield_best = float('inf')

        pose = self.odom_pose
        pts_all_odom = []
        pts_front_odom = []
        ang = msg.angle_min
        inc = msg.angle_increment
        rmin = max(0.14, msg.range_min)
        rmax = msg.range_max
        cos_y = math.cos(pose[2]) if pose else 1.0
        sin_y = math.sin(pose[2]) if pose else 0.0

        for idx, r in enumerate(msg.ranges):
            if rmin < r < rmax:
                in_front = -self.yield_half_rad <= ang <= self.yield_half_rad
                if -self.front_half_rad <= ang <= self.front_half_rad and r < bumper_best:
                    bumper_best = r
                if in_front and r < yield_best:
                    yield_best = r
                if pose is not None and idx % 4 == 0 and r < 2.6:
                    lx = 0.10 + r * math.cos(ang)
                    ly = r * math.sin(ang)
                    ox = pose[0] + lx * cos_y - ly * sin_y
                    oy = pose[1] + lx * sin_y + ly * cos_y
                    pts_all_odom.append((ox, oy))
                    if in_front and r <= self.yield_detect_range:
                        pts_front_odom.append((ox, oy))
            ang += inc

        self.min_bumper_dist = bumper_best
        self.min_yield_dist = yield_best
        self.publish_dynamic_speed(now, yield_best)

        if not self.enable_yield or pose is None:
            return

        if self.yielding:
            elapsed = now - self.yield_start
            if elapsed >= self.yield_min_sec and yield_best > self.yield_clear_range:
                self.yielding = False
                self.yield_cooldown_until = now + self.yield_cooldown_sec
                self.cautious_until = now + self.post_yield_cautious_sec
                self.get_logger().info(
                    f'[YIELD] Corredor livre ({yield_best:.2f} m) apos {elapsed:.1f}s; retomando!'
                )
            elif elapsed >= self.yield_max_sec:
                self.yielding = False
                self.yield_cooldown_until = now + self.yield_cooldown_sec
                self.cautious_until = now + self.post_yield_cautious_sec
                self.get_logger().info(
                    f'[YIELD] Observacao ({elapsed:.1f}s, dist={yield_best:.2f}m) concluida; retomando com cautela.'
                )

        if (not self.yielding and now >= self.yield_cooldown_until
                and yield_best <= self.yield_detect_range
                and self.odom_wz < 0.6 and pts_front_odom):
            ref_pts = None
            for t_old, old_pts in self.scan_history:
                if 0.30 <= (now - t_old) <= 0.65:
                    ref_pts = old_pts
                    break
            if ref_pts:
                moving_hits = 0
                for ox, oy in pts_front_odom:
                    min_d2 = min((ox - rx) ** 2 + (oy - ry) ** 2 for rx, ry in ref_pts)
                    if min_d2 >= self.motion_disp_sq:
                        moving_hits += 1
                        if moving_hits >= self.motion_min_rays:
                            self.yielding = True
                            self.yield_start = now
                            self.get_logger().info(
                                f'[YIELD] Obstaculo movel detectado a {yield_best:.2f} m! '
                                f'Parando para observar passagem...'
                            )
                            break

        self.scan_history.append((now, pts_all_odom))

    def on_cmd_vel(self, msg: Twist):
        out = Twist()
        out.linear.x = msg.linear.x
        out.linear.y = msg.linear.y
        out.linear.z = msg.linear.z
        out.angular.x = msg.angular.x
        out.angular.y = msg.angular.y
        out.angular.z = msg.angular.z

        if self.yielding:
            if self.min_yield_dist < 0.45:
                # Recuo defensivo curto se o carrinho estiver vindo direto na frente
                out.linear.x = -0.22
                out.angular.z = 0.0
            elif out.linear.x > 0.0:
                out.linear.x = 0.0
                out.angular.z = 0.0
        elif self.enable_safety and out.linear.x > 0.0 and self.min_bumper_dist <= self.stop_dist:
            out.linear.x = 0.0

        self.cmd_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = NavBridgeNode()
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
