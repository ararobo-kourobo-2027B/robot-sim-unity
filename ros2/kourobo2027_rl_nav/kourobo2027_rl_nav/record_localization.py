"""Records gn10-pointcloud-localization output with the receive time, for calibration and evaluation.

    ros2 run kourobo2027_rl_nav record_localization --ros-args -p output:=/tmp/pose.csv -p duration:=120.0

With use_sim_time (default true) the receive time is the simulator clock, so
receive_time - stamp is the delay the controller sees.
"""
import csv
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.parameter import Parameter


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LocalizationRecorder(Node):
    def __init__(self):
        super().__init__("rl_nav_localization_recorder",
                         parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.declare_parameter("output", "localization.csv")
        self.declare_parameter("pose_topic", "/platform_constraint")
        self.declare_parameter("duration", 120.0)
        self._file = open(self.get_parameter("output").value, "w", newline="", encoding="utf-8")
        self._csv = csv.writer(self._file)
        self._csv.writerow(["receive_time", "stamp", "x", "y", "yaw", "cov_xx"])
        self._duration = float(self.get_parameter("duration").value)
        self._start = None
        self.count = 0
        self.create_subscription(PoseWithCovarianceStamped, self.get_parameter("pose_topic").value, self._on_pose, 50)

    def _on_pose(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose
        self._csv.writerow([f"{now:.9f}", f"{stamp:.9f}", p.position.x, p.position.y, _yaw(p.orientation),
                            msg.pose.covariance[0]])
        self._file.flush()
        self.count += 1
        if self._start is None:
            self._start = now

    def done(self):
        if self._start is None:
            return False
        return self.get_clock().now().nanoseconds * 1e-9 - self._start >= self._duration

    def close(self):
        self._file.close()


def main():
    rclpy.init()
    node = LocalizationRecorder()
    try:
        while rclpy.ok() and not node.done():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.get_logger().info(f"recorded {node.count} poses")
    node.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
