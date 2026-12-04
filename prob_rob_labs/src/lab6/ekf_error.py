import math

import message_filters
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y**2 + q.z**2),
    )


class EkfError(Node):
    def __init__(self):
        super().__init__('ekf_error')

        self.declare_parameter('gt_pose_topic', '/tb3/ground_truth/pose')
        self.declare_parameter('ekf_pose_topic', '/ekf_pose')
        self.declare_parameter('position_error_topic', '/ekf_error/position')
        self.declare_parameter('orientation_error_topic', '/ekf_error/orientation')
        self.declare_parameter('sync_slop', 0.1)

        gt_topic = self.get_parameter('gt_pose_topic').value
        ekf_topic = self.get_parameter('ekf_pose_topic').value
        pos_topic = self.get_parameter('position_error_topic').value
        ori_topic = self.get_parameter('orientation_error_topic').value
        sync_slop = float(self.get_parameter('sync_slop').value)

        self._pos_err_pub = self.create_publisher(Float64, pos_topic, 10)
        self._ori_err_pub = self.create_publisher(Float64, ori_topic, 10)

        self._ekf_sub = message_filters.Subscriber(
            self, PoseWithCovarianceStamped, ekf_topic, qos_profile=10
        )
        self._gt_sub = message_filters.Subscriber(
            self, PoseStamped, gt_topic, qos_profile=10
        )
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [self._ekf_sub, self._gt_sub],
            queue_size=30,
            slop=sync_slop,
        )
        self._sync.registerCallback(self._on_sync)

        self.get_logger().info(
            f'Comparing {ekf_topic} vs {gt_topic}; '
            f'publishing errors on {pos_topic} and {ori_topic}'
        )

    def _on_sync(
        self,
        ekf_msg: PoseWithCovarianceStamped,
        gt_msg: PoseStamped,
    ):
        dx = ekf_msg.pose.pose.position.x - gt_msg.pose.position.x
        dy = ekf_msg.pose.pose.position.y - gt_msg.pose.position.y
        ekf_yaw = quaternion_to_yaw(ekf_msg.pose.pose.orientation)
        gt_yaw = quaternion_to_yaw(gt_msg.pose.orientation)

        pos_err = math.hypot(dx, dy)
        ori_err = wrap_angle(ekf_yaw - gt_yaw)

        if not (math.isfinite(pos_err) and math.isfinite(ori_err)):
            return

        pos_msg = Float64()
        pos_msg.data = float(pos_err)
        self._pos_err_pub.publish(pos_msg)

        ori_msg = Float64()
        ori_msg.data = float(ori_err)
        self._ori_err_pub.publish(ori_msg)


def main():
    rclpy.init()
    node = EkfError()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
