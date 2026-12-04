import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y**2 + q.z**2),
    )


class MapOdomBroadcaster(Node):
    def __init__(self):
        super().__init__('map_odom_broadcaster')

        self.declare_parameter('ekf_pose_topic', '/ekf_pose_updated')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_rate_hz', 30.0)

        pose_topic = self.get_parameter('ekf_pose_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        if publish_rate_hz <= 0.0:
            raise ValueError('publish_rate_hz must be greater than zero')

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self)

        # Planar map -> odom transform (x, y, yaw); updated only on measurement-corrected poses.
        self._map_to_odom = None
        self._last_published_stamp_ns = None

        self._pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            pose_topic,
            self._on_ekf_pose,
            10,
        )
        self._timer = self.create_timer(1.0 / publish_rate_hz, self._on_timer)

        self.get_logger().info(
            f'Subscribing to {pose_topic}; broadcasting {self.map_frame} -> '
            f'{self.odom_frame} at {publish_rate_hz:.1f} Hz'
        )

    def _lookup_odom_to_base(self, stamp):
        target_time = Time.from_msg(stamp)
        try:
            return self._tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                target_time,
            )
        except TransformException:
            return self._tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                Time(),
            )

    def _on_ekf_pose(self, msg: PoseWithCovarianceStamped):
        mx = float(msg.pose.pose.position.x)
        my = float(msg.pose.pose.position.y)
        mtheta = quaternion_to_yaw(msg.pose.pose.orientation)
        if not all(math.isfinite(v) for v in (mx, my, mtheta)):
            return

        try:
            odom_to_base = self._lookup_odom_to_base(msg.header.stamp)
        except TransformException as exc:
            self.get_logger().warning(
                f'Waiting for {self.odom_frame} -> {self.base_frame} transform: {exc}',
                throttle_duration_sec=2.0,
            )
            return

        ox = float(odom_to_base.transform.translation.x)
        oy = float(odom_to_base.transform.translation.y)
        otheta = quaternion_to_yaw(odom_to_base.transform.rotation)
        if not all(math.isfinite(v) for v in (ox, oy, otheta)):
            return

        # T_map_odom = T_map_base * inv(T_odom_base) in SE(2)
        yaw_mo = wrap_angle(mtheta - otheta)
        c = math.cos(yaw_mo)
        s = math.sin(yaw_mo)
        tx_mo = mx - (c * ox - s * oy)
        ty_mo = my - (s * ox + c * oy)

        self._map_to_odom = (tx_mo, ty_mo, yaw_mo)

    def _on_timer(self):
        if self._map_to_odom is None:
            return

        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if now_ns <= 0:
            return
        if (
            self._last_published_stamp_ns is not None
            and now_ns <= self._last_published_stamp_ns
        ):
            return
        self._last_published_stamp_ns = now_ns

        tx, ty, yaw = self._map_to_odom
        tf_msg = TransformStamped()
        tf_msg.header.stamp = now.to_msg()
        tf_msg.header.frame_id = self.map_frame
        tf_msg.child_frame_id = self.odom_frame
        tf_msg.transform.translation.x = tx
        tf_msg.transform.translation.y = ty
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = 0.0
        tf_msg.transform.rotation.y = 0.0
        tf_msg.transform.rotation.z = math.sin(yaw / 2.0)
        tf_msg.transform.rotation.w = math.cos(yaw / 2.0)

        self._tf_broadcaster.sendTransform(tf_msg)


def main():
    rclpy.init()
    node = MapOdomBroadcaster()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
