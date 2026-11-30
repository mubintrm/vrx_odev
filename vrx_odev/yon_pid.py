import csv
import math
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class YonPID(Node):
    def __init__(self):
        super().__init__('yon_pid')
        self.declare_parameter('kp', 400.0)
        self.declare_parameter('ki', 40.0)
        self.declare_parameter('kd', 500.0)
        self.declare_parameter('t0', 300.0)
        self.declare_parameter('step_duration', 30.0)
        self.declare_parameter('run_name', 'pid')

        self.kp = float(self.get_parameter('kp').value)
        self.ki = float(self.get_parameter('ki').value)
        self.kd = float(self.get_parameter('kd').value)
        self.t0 = float(self.get_parameter('t0').value)
        self.step_dur = float(self.get_parameter('step_duration').value)
        self.run_name = str(self.get_parameter('run_name').value)

        self.psi = None
        self.psi0 = None
        self.r = 0.0
        self.lat0 = None
        self.lon0 = None
        self.x = 0.0
        self.y = 0.0

        self.integral = 0.0
        self.start_time = None
        self.last_time = None
        self.done = False

        results_dir = os.path.expanduser('~/vrx_ws/src/vrx_odev/results')
        os.makedirs(results_dir, exist_ok=True)
        self.csv_path = os.path.join(results_dir, f'yon_{self.run_name}.csv')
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
        self.ref_pub = self.create_publisher(Float64, '/yon_pid/psi_ref_deg', 10)
        self.psi_pub = self.create_publisher(Float64, '/yon_pid/psi_deg', 10)

        self.timer = self.create_timer(0.05, self.loop)
        self.get_logger().info(
            f'Deney basladi [{self.run_name}]: Kp={self.kp}, Ki={self.ki}, Kd={self.kd}'
        )

    def imu_cb(self, msg):
        q = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.psi = math.atan2(siny, cosy)
        if self.psi0 is None:
            self.psi0 = self.psi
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

    def loop(self):
        if self.psi is None or self.done:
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
        total_dur = 4.0 * self.step_dur
        if elapsed >= total_dur:
            self.stop_boat()
            self.done = True
            self.get_logger().info(f'Deney tamamlandi! Kayit: {self.csv_path}')
            return

        step_idx = int(elapsed // self.step_dur)
        offsets_deg = [0.0, 90.0, -90.0, 0.0]
        psi_ref = wrap_angle(self.psi0 + math.radians(offsets_deg[step_idx]))

        e = wrap_angle(psi_ref - self.psi)

        new_int = self.integral + e * dt
        u_test = self.kp * e + self.ki * new_int - self.kd * self.r
        if abs(self.t0 - u_test) <= 1000.0 and abs(self.t0 + u_test) <= 1000.0:
            self.integral = new_int

        u = self.kp * e + self.ki * self.integral - self.kd * self.r
        t_left = max(-1000.0, min(1000.0, self.t0 - u))
        t_right = max(-1000.0, min(1000.0, self.t0 + u))

        self.left_pub.publish(Float64(data=float(t_left)))
        self.right_pub.publish(Float64(data=float(t_right)))
        self.ref_pub.publish(Float64(data=math.degrees(psi_ref)))
        self.psi_pub.publish(Float64(data=math.degrees(self.psi)))

        self.writer.writerow([
            f'{elapsed:.3f}', f'{psi_ref:.5f}', f'{self.psi:.5f}', f'{e:.5f}',
            f'{t_left:.2f}', f'{t_right:.2f}', f'{self.x:.3f}', f'{self.y:.3f}'
        ])

        self.get_logger().info(
            f't={elapsed:5.1f}s | Adim {step_idx+1}/4 | '
            f'Hedef:{math.degrees(psi_ref):+6.1f}° | Yon:{math.degrees(self.psi):+6.1f}° | '
            f'Hata:{math.degrees(e):+6.1f}°',
            throttle_duration_sec=1.0,
        )

    def cleanup(self):
        self.stop_boat()
        if not self.csv_file.closed:
            self.csv_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = YonPID()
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
