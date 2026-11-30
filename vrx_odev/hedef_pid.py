import csv
import math
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class HedefPID(Node):
    def __init__(self):
        super().__init__('hedef_pid')
        self.declare_parameter('kp', 400.0)
        self.declare_parameter('ki', 10.0)
        self.declare_parameter('kd', 150.0)
        self.declare_parameter('t_max', 400.0)
        self.declare_parameter('k_dist', 35.0)
        self.declare_parameter('reach_radius', 3.0)
        self.declare_parameter('waypoints_x', [-15.0, -40.0, -25.0])
        self.declare_parameter('waypoints_y', [25.0, 35.0, 5.0])

        self.kp = float(self.get_parameter('kp').value)
        self.ki = float(self.get_parameter('ki').value)
        self.kd = float(self.get_parameter('kd').value)
        self.t_max = float(self.get_parameter('t_max').value)
        self.k_dist = float(self.get_parameter('k_dist').value)
        self.reach_radius = float(self.get_parameter('reach_radius').value)

        wx = list(self.get_parameter('waypoints_x').value)
        wy = list(self.get_parameter('waypoints_y').value)
        self.waypoints = list(zip(wx, wy))
        self.wp_idx = 0
        self.arrivals = []

        self.psi = None
        self.r = 0.0
        self.lat0 = None
        self.lon0 = None
        self.x = None
        self.y = None

        self.integral = 0.0
        self.start_time = None
        self.last_time = None
        self.done = False

        results_dir = os.path.expanduser('~/vrx_ws/src/vrx_odev/results')
        os.makedirs(results_dir, exist_ok=True)
        self.csv_path = os.path.join(results_dir, 'hedef_yol.csv')
        self.arr_path = os.path.join(results_dir, 'hedef_sureler.csv')
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(['t', 'psi_ref', 'psi', 'e', 'T_sol', 'T_sag', 'x', 'y'])

        self.imu_sub = self.create_subscription(
            Imu, '/wamv/sensors/imu/imu/data', self.imu_cb, 10
        )
        self.gps_sub = self.create_subscription(
            NavSatFix, '/wamv/sensors/gps/gps/fix', self.gps_cb, 10
        )
        self.left_pub = self.create_publisher(Float64, '/wamv/thrusters/left/thrust', 10)
        self.right_pub = self.create_publisher(Float64, '/wamv/thrusters/right/thrust', 10)

        self.timer = self.create_timer(0.05, self.loop)
        self.get_logger().info(f'Hedef takibi basladi. Toplam {len(self.waypoints)} hedef var.')

    def imu_cb(self, msg):
        q = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.psi = math.atan2(siny, cosy)
        self.r = msg.angular_velocity.z

    def gps_cb(self, msg):
        lat = math.radians(msg.latitude)
        lon = math.radians(msg.longitude)
        if self.lat0 is None:
            self.lat0 = lat
            self.lon0 = lon
        r_earth = 6371000.0
        self.x = r_earth * (lon - self.lon0) * math.cos(self.lat0)
        self.y = r_earth * (lat - self.lat0)

    def stop_boat(self):
        for _ in range(5):
            self.left_pub.publish(Float64(data=0.0))
            self.right_pub.publish(Float64(data=0.0))

    def save_arrivals(self):
        with open(self.arr_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['hedef_no', 'x_hedef', 'y_hedef', 'varis_suresi_s'])
            for row in self.arrivals:
                w.writerow(row)

    def loop(self):
        if self.psi is None or self.x is None or self.done:
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:
            return
        if self.start_time is None:
            self.start_time = now
            self.last_time = now
            return

        dt = now - self.last_time
        if dt <= 0.0 or dt > 1.0:
            self.last_time = now
            return
        self.last_time = now
        elapsed = now - self.start_time

        xh, yh = self.waypoints[self.wp_idx]
        d = math.hypot(xh - self.x, yh - self.y)

        if d < self.reach_radius:
            self.arrivals.append((self.wp_idx + 1, xh, yh, round(elapsed, 2)))
            self.get_logger().info(
                f'>>> Hedef {self.wp_idx + 1} ({xh}, {yh}) ULASILDI! Sure: {elapsed:.2f} s'
            )
            self.wp_idx += 1
            self.integral = 0.0
            if self.wp_idx >= len(self.waypoints):
                self.stop_boat()
                self.save_arrivals()
                self.done = True
                self.get_logger().info('Tum hedefler tamamlandi, tekne durduruldu!')
                return
            xh, yh = self.waypoints[self.wp_idx]
            d = math.hypot(xh - self.x, yh - self.y)

        psi_ref = math.atan2(yh - self.y, xh - self.x)
        e = wrap_angle(psi_ref - self.psi)
        t0 = min(self.t_max, self.k_dist * d)

        new_int = self.integral + e * dt
        u_test = self.kp * e + self.ki * new_int - self.kd * self.r
        if abs(t0 - u_test) <= 1000.0 and abs(t0 + u_test) <= 1000.0:
            self.integral = new_int

        u = self.kp * e + self.ki * self.integral - self.kd * self.r
        t_left = max(-1000.0, min(1000.0, t0 - u))
        t_right = max(-1000.0, min(1000.0, t0 + u))

        self.left_pub.publish(Float64(data=float(t_left)))
        self.right_pub.publish(Float64(data=float(t_right)))

        self.writer.writerow([
            f'{elapsed:.3f}', f'{psi_ref:.5f}', f'{self.psi:.5f}', f'{e:.5f}',
            f'{t_left:.2f}', f'{t_right:.2f}', f'{self.x:.3f}', f'{self.y:.3f}'
        ])

        self.get_logger().info(
            f't={elapsed:5.1f}s | Hedef {self.wp_idx+1}/{len(self.waypoints)} | '
            f'Mesafe: {d:5.1f}m | Konum: ({self.x:5.1f}, {self.y:5.1f})',
            throttle_duration_sec=1.0,
        )

    def cleanup(self):
        self.stop_boat()
        if not self.csv_file.closed:
            self.csv_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = HedefPID()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
