import math
import os
import numpy as np
import rclpy
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from prob_rob_msgs.msg import Point2DArrayStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from tf2_ros import Buffer, TransformException, TransformListener

EPS = 1e-6
OMEGA_EPS = 1e-5
EDGE_MARGIN = 15


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y**2 + q.z**2),
    )


def measurement_variances(prior_distance_m: float) -> tuple[float, float]:
    if prior_distance_m < 0:
        raise ValueError('Distance cannot be negative')

    if prior_distance_m < 1.0:
        sigma_distance = 7.1
        sigma_bearing = 0.07
    else:
        sigma_distance = max(0.01, 0.013 * prior_distance_m)
        sigma_bearing = 0.003

    return sigma_distance**2, sigma_bearing**2


class EkfLocalization(Node):
    def __init__(self):
        super().__init__('ekf_localization')

        default_map = os.path.join(
            get_package_share_directory('prob_rob_labs'),
            'config',
            'landmark_map.yaml',
        )
        self.declare_parameter('map_path', default_map)
        self.declare_parameter('initial_x', -1.5)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_theta', 0.0)
        self.declare_parameter('initial_cov_xy', 0.1)
        self.declare_parameter('initial_cov_theta', 0.05)
        self.declare_parameter('alpha1', 0.1)
        self.declare_parameter('alpha2', 0.1)
        self.declare_parameter('alpha3', 0.1)
        self.declare_parameter('alpha4', 0.1)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('ekf_pose_topic', '/ekf_pose')
        self.declare_parameter('ekf_updated_pose_topic', '/ekf_pose_updated')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('camera_frame', 'camera_rgb_frame')
        self.declare_parameter('camera_offset_x', 0.076)
        self.declare_parameter('camera_offset_y', 0.0)
        self.declare_parameter('camera_offset_yaw', 0.0)

        map_path = self.get_parameter('map_path').value
        with open(map_path, 'r', encoding='utf-8') as map_file:
            self.landmarks = yaml.safe_load(map_file)['landmarks']

        self.alpha1 = float(self.get_parameter('alpha1').value)
        self.alpha2 = float(self.get_parameter('alpha2').value)
        self.alpha3 = float(self.get_parameter('alpha3').value)
        self.alpha4 = float(self.get_parameter('alpha4').value)

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.camera_offset = (
            float(self.get_parameter('camera_offset_x').value),
            float(self.get_parameter('camera_offset_y').value),
            float(self.get_parameter('camera_offset_yaw').value),
        )
        self._camera_tf_resolved = False

        self.mu = np.array([
            float(self.get_parameter('initial_x').value),
            float(self.get_parameter('initial_y').value),
            wrap_angle(float(self.get_parameter('initial_theta').value)),
        ], dtype=float)
        cov_xy = float(self.get_parameter('initial_cov_xy').value)
        cov_theta = float(self.get_parameter('initial_cov_theta').value)
        self.sigma = np.diag([cov_xy, cov_xy, cov_theta])

        self.state_time_ns = None
        self.last_v = 0.0
        self.last_w = 0.0

        self.fx = None
        self.fy = None
        self.cx = None
        self.image_width = None
        self.image_height = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            self.get_parameter('ekf_pose_topic').value,
            10,
        )
        self._updated_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            self.get_parameter('ekf_updated_pose_topic').value,
            10,
        )

        self._odom_sub = self.create_subscription(
            Odometry,
            self.get_parameter('odom_topic').value,
            self._on_odom,
            qos_profile_sensor_data,
        )

        self._camera_sub = self.create_subscription(
            CameraInfo,
            '/camera/camera_info',
            self._on_camera,
            qos_profile_sensor_data,
        )

        self.corner_subscriptions = []
        for color in self.landmarks:
            subscription = self.create_subscription(
                Point2DArrayStamped,
                f'/vision_{color}/corners',
                lambda msg, landmark_color=color:
                    self._on_corners(landmark_color, msg),
                qos_profile_sensor_data,
            )
            self.corner_subscriptions.append(subscription)

    @staticmethod
    def _stamp_to_ns(stamp) -> int:
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def _get_camera_offset(self) -> tuple[float, float, float]:
        if not self._camera_tf_resolved:
            try:
                tf = self._tf_buffer.lookup_transform(
                    self.base_frame,
                    self.camera_frame,
                    Time(),
                )
                t = tf.transform.translation
                yaw = quaternion_to_yaw(tf.transform.rotation)
                self.camera_offset = (float(t.x), float(t.y), float(yaw))
                self._camera_tf_resolved = True
            except TransformException:
                pass
        return self.camera_offset

    def _base_to_camera(self, mu, sigma):
        dx, dy, dyaw = self._get_camera_offset()
        theta = mu[2]
        c = math.cos(theta)
        s = math.sin(theta)

        mu_c = np.array([
            mu[0] + dx * c - dy * s,
            mu[1] + dx * s + dy * c,
            wrap_angle(theta + dyaw),
        ], dtype=float)

        J = np.array([
            [1.0, 0.0, -dx * s - dy * c],
            [0.0, 1.0, dx * c - dy * s],
            [0.0, 0.0, 1.0],
        ], dtype=float)
        sigma_c = J @ sigma @ J.T
        return mu_c, sigma_c

    def _camera_to_base(self, mu_c, sigma_c):
        dx, dy, dyaw = self._get_camera_offset()
        theta = wrap_angle(mu_c[2] - dyaw)
        c = math.cos(theta)
        s = math.sin(theta)

        mu_b = np.array([
            mu_c[0] - (dx * c - dy * s),
            mu_c[1] - (dx * s + dy * c),
            theta,
        ], dtype=float)

        J = np.array([
            [1.0, 0.0, dx * s + dy * c],
            [0.0, 1.0, -dx * c + dy * s],
            [0.0, 0.0, 1.0],
        ], dtype=float)
        sigma_b = J @ sigma_c @ J.T
        sigma_b = 0.5 * (sigma_b + sigma_b.T)
        return mu_b, sigma_b

    def _predict(self, dt: float, v: float, w: float):
        if dt <= 0.0:
            return

        theta = self.mu[2]
        if abs(w) < OMEGA_EPS:
            c = math.cos(theta)
            s = math.sin(theta)

            self.mu = np.array([
                self.mu[0] + v * dt * c,
                self.mu[1] + v * dt * s,
                wrap_angle(theta + w * dt),
            ], dtype=float)

            G = np.array([
                [1.0, 0.0, -v * dt * s],
                [0.0, 1.0, v * dt * c],
                [0.0, 0.0, 1.0],
            ], dtype=float)

            V = np.array([
                [dt * c, -0.5 * v * dt * dt * s],
                [dt * s, 0.5 * v * dt * dt * c],
                [0.0, dt],
            ], dtype=float)
        else:
            theta_next = theta + w * dt
            s = math.sin(theta)
            c = math.cos(theta)
            s_next = math.sin(theta_next)
            c_next = math.cos(theta_next)
            ratio = v / w

            self.mu = np.array([
                self.mu[0] - ratio * s + ratio * s_next,
                self.mu[1] + ratio * c - ratio * c_next,
                wrap_angle(theta_next),
            ], dtype=float)

            G = np.array([
                [1.0, 0.0, -ratio * c + ratio * c_next],
                [0.0, 1.0, -ratio * s + ratio * s_next],
                [0.0, 0.0, 1.0],
            ], dtype=float)

            V = np.array([
                [
                    (-s + s_next) / w,
                    v * (s - s_next) / (w * w) + v * c_next * dt / w,
                ],
                [
                    (c - c_next) / w,
                    -v * (c - c_next) / (w * w) + v * s_next * dt / w,
                ],
                [0.0, dt],
            ], dtype=float)

        M = np.array([
            [self.alpha1 * v * v + self.alpha2 * w * w, 0.0],
            [0.0, self.alpha3 * v * v + self.alpha4 * w * w],
        ], dtype=float)

        self.sigma = G @ self.sigma @ G.T + V @ M @ V.T
        self.sigma = 0.5 * (self.sigma + self.sigma.T)

    def _update(self, color: str, distance: float, bearing: float):
        landmark = self.landmarks[color]
        mx = float(landmark['x'])
        my = float(landmark['y'])

        mu_c, sigma_c = self._base_to_camera(self.mu, self.sigma)

        dx = mx - mu_c[0]
        dy = my - mu_c[1]
        q = dx * dx + dy * dy
        if q < EPS:
            return

        sqrt_q = math.sqrt(q)
        expected_bearing = wrap_angle(math.atan2(dy, dx) - mu_c[2])

        H = np.array([
            [-dx / sqrt_q, -dy / sqrt_q, 0.0],
            [dy / q, -dx / q, -1.0],
        ], dtype=float)

        var_distance, var_bearing = measurement_variances(sqrt_q)
        Q = np.diag([var_distance, var_bearing])

        S = H @ sigma_c @ H.T + Q
        K = np.linalg.solve(S.T, (sigma_c @ H.T).T).T

        innovation = np.array([
            distance - sqrt_q,
            wrap_angle(bearing - expected_bearing),
        ], dtype=float)

        mu_c = mu_c + K @ innovation
        mu_c[2] = wrap_angle(mu_c[2])

        I_KH = np.eye(3) - K @ H
        sigma_c = I_KH @ sigma_c

        self.mu, self.sigma = self._camera_to_base(mu_c, sigma_c)

    def _publish_pose(self, stamp_ns: int, measurement_updated: bool = False):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
            stamp_ns, 1_000_000_000
        )
        msg.header.frame_id = self.map_frame

        msg.pose.pose.position.x = float(self.mu[0])
        msg.pose.pose.position.y = float(self.mu[1])
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(self.mu[2] / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.mu[2] / 2.0)

        slots = (0, 1, 5)
        for r, slot_r in enumerate(slots):
            for c, slot_c in enumerate(slots):
                msg.pose.covariance[slot_r * 6 + slot_c] = float(
                    self.sigma[r, c]
                )

        self._pose_pub.publish(msg)
        if measurement_updated:
            self._updated_pose_pub.publish(msg)

    def _on_camera(self, msg):
        self.fx = msg.p[0]
        self.fy = msg.p[5]
        self.cx = msg.p[2]
        self.image_width = msg.width
        self.image_height = msg.height

    def _on_odom(self, msg):
        v = float(msg.twist.twist.linear.x)
        w = float(msg.twist.twist.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            return

        stamp_ns = self._stamp_to_ns(msg.header.stamp)
        if self.state_time_ns is None:
            self.state_time_ns = stamp_ns
            self.last_v = v
            self.last_w = w
            return

        dt = (stamp_ns - self.state_time_ns) * 1e-9
        if dt < 0.0:
            return

        self.last_v = v
        self.last_w = w
        if dt > 0.0:
            self._predict(dt, v, w)
        self.state_time_ns = stamp_ns
        self._publish_pose(stamp_ns)

    def estimate_center(self, corners):
        if not corners or not self.image_width:
            return None

        x_min = x_max = corners[0].x
        y_min = y_max = corners[0].y

        for point in corners:
            if not (math.isfinite(point.x) and math.isfinite(point.y)):
                return None
            x_min = min(x_min, point.x)
            x_max = max(x_max, point.x)
            y_min = min(y_min, point.y)
            y_max = max(y_max, point.y)

        if x_min <= EDGE_MARGIN or x_max >= self.image_width - EDGE_MARGIN:
            return None

        height = y_max - y_min
        if height <= 0:
            return None

        center_x = (x_min + x_max) / 2.0
        return height, center_x

    def estimate_measurement(self, color, corners):
        if not all(k is not None and math.isfinite(k) for k in (self.fx, self.fy, self.cx)):
            return None

        if self.fx <= 0 or self.fy <= 0:
            return None

        center = self.estimate_center(corners)
        if center is None:
            return None

        pixel_height, center_x = center
        bearing = math.atan((self.cx - center_x) / self.fx)

        denominator = pixel_height * math.cos(bearing)
        if abs(denominator) < EPS:
            return None

        landmark_height = self.landmarks[color]['height']
        distance = landmark_height * self.fy / denominator
        if not (math.isfinite(distance) and math.isfinite(bearing)) or distance <= 0:
            return None

        return distance, bearing

    def _on_corners(self, color, msg):
        measurement = self.estimate_measurement(color, msg.points)
        if measurement is None:
            return

        stamp_ns = self._stamp_to_ns(msg.header.stamp)
        if self.state_time_ns is None:
            self.state_time_ns = stamp_ns
            return

        dt = (stamp_ns - self.state_time_ns) * 1e-9
        if dt < 0.0:
            return

        if dt > 0.0:
            self._predict(dt, self.last_v, self.last_w)

        distance, bearing = measurement
        self._update(color, distance, bearing)
        self.state_time_ns = stamp_ns
        self._publish_pose(stamp_ns, measurement_updated=True)


def main():
    rclpy.init()
    node = EkfLocalization()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
