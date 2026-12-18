"""ROS 2 node that runs the trained go-to-pose policy.

Inputs: the gn10-pointcloud-localization pose (/platform_constraint) only, plus a goal.
Output: /cmd_vel (geometry_msgs/Twist, robot frame), every spec.control_period_s.

Topics (names are parameters):
  sub  /platform_constraint  geometry_msgs/PoseWithCovarianceStamped  gn10 pose in map
  sub  /rl_nav/goal          geometry_msgs/PoseStamped                goal pose in map
  sub  /rl_nav/cancel        std_msgs/Empty                           stop and drop the goal
  pub  /cmd_vel              geometry_msgs/Twist
  pub  /rl_nav/status        std_msgs/String (JSON)                   state, errors, pose age
"""
import json
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Empty, String

from .nav_features import (NavGeometry, NavObservationBuilder, NavSpec, PoseSample, action_to_twist,
                           wrap_angle)
from .policy import OnnxPolicy


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _stamp(t):
    return t.sec + t.nanosec * 1e-9


class RlNavNode(Node):
    def __init__(self):
        super().__init__("kourobo2027_rl_nav")
        p = self.declare_parameter
        p("model_dir", "")
        p("model_file", "policy.onnx")
        p("spec_file", "nav_spec.json")
        p("team", "tag1_left")
        p("map_frame", "map")
        p("pose_topic", "/platform_constraint")
        p("goal_topic", "/rl_nav/goal")
        p("cancel_topic", "/rl_nav/cancel")
        p("cmd_vel_topic", "/cmd_vel")
        p("status_topic", "/rl_nav/status")
        # gn10 publishes an IMU-predicted pose (larger covariance) when it rejects a scan; training never saw those.
        p("accept_predicted_pose", False)
        p("predicted_covariance_threshold", 0.01)
        p("max_pose_age", 0.3)
        # stop: on arrival publish zero until the estimate leaves resume_factor x tolerance. policy: keep the policy on.
        p("hold_mode", "stop")
        p("resume_factor", 2.0)
        p("arrival_tolerance_xy", -1.0)
        p("arrival_tolerance_yaw", -1.0)
        p("arrival_hold_s", -1.0)
        # Arrival: inside the tolerance for arrival_hold_s without a break. gn10's white noise (~4 mm) makes the 0.1 s
        # velocity estimate noisy (~0.05 m/s per axis), so the speed check is only a loose guard.
        p("arrival_speed", 0.15)
        p("goal_margin", 0.08)
        p("speed_scale", 1.0)

        model_dir = self.get_parameter("model_dir").value
        if not model_dir:
            raise RuntimeError("parameter model_dir is required (directory with policy.onnx and nav_spec.json)")
        spec_path = os.path.join(model_dir, self.get_parameter("spec_file").value)
        model_path = os.path.join(model_dir, self.get_parameter("model_file").value)
        self.spec = NavSpec.load(spec_path)
        self.geometry = NavGeometry(self.spec, self.get_parameter("team").value)
        self.builder = NavObservationBuilder(self.spec)
        self.policy = OnnxPolicy(model_path, self.spec.observation_size, self.spec.action_size)

        def param_or_spec(name, spec_value):
            v = float(self.get_parameter(name).value)
            return v if v > 0 else spec_value

        self.tol_xy = param_or_spec("arrival_tolerance_xy", self.spec.arrival_tolerance_xy)
        self.tol_yaw = param_or_spec("arrival_tolerance_yaw", self.spec.arrival_tolerance_yaw)
        self.hold_s = param_or_spec("arrival_hold_s", self.spec.arrival_hold_s)
        self.arrival_speed = float(self.get_parameter("arrival_speed").value)
        self.goal_margin = float(self.get_parameter("goal_margin").value)
        self.max_pose_age = float(self.get_parameter("max_pose_age").value)
        self.hold_mode = self.get_parameter("hold_mode").value
        self.resume_factor = float(self.get_parameter("resume_factor").value)
        self.accept_predicted = bool(self.get_parameter("accept_predicted_pose").value)
        self.predicted_cov = float(self.get_parameter("predicted_covariance_threshold").value)
        self.speed_scale = min(1.0, max(0.0, float(self.get_parameter("speed_scale").value)))
        self.map_frame = self.get_parameter("map_frame").value

        self.goal = None
        self.goal_id = 0
        self.prev_action = [0.0, 0.0, 0.0]
        self.state = "idle"
        self.settled_since = None
        self.arrived_at = None
        self.last_status = 0.0

        self.cmd_pub = self.create_publisher(Twist, self.get_parameter("cmd_vel_topic").value, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, self.get_parameter("status_topic").value, latched)
        self.create_subscription(PoseWithCovarianceStamped, self.get_parameter("pose_topic").value, self.on_pose, 50)
        self.create_subscription(PoseStamped, self.get_parameter("goal_topic").value, self.on_goal, 10)
        self.create_subscription(Empty, self.get_parameter("cancel_topic").value, self.on_cancel, 10)
        self.timer = self.create_timer(self.spec.control_period_s, self.on_tick)
        self.get_logger().info(
            f"policy {model_path} ({self.spec.observation_size} obs) team {self.geometry.team}, "
            f"{1.0 / self.spec.control_period_s:.0f} Hz, tolerance {self.tol_xy:.3f} m / "
            f"{math.degrees(self.tol_yaw):.1f} deg, hold_mode {self.hold_mode}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg: PoseWithCovarianceStamped):
        if msg.header.frame_id and msg.header.frame_id != self.map_frame:
            return
        if not self.accept_predicted and msg.pose.covariance[0] >= self.predicted_cov:
            return
        p = msg.pose.pose
        self.builder.add_pose(PoseSample(_stamp(msg.header.stamp), p.position.x, p.position.y, _yaw(p.orientation)))

    def on_goal(self, msg: PoseStamped):
        if msg.header.frame_id and msg.header.frame_id != self.map_frame:
            self.get_logger().warn(f"goal in frame '{msg.header.frame_id}' ignored; send it in '{self.map_frame}'")
            return
        p = msg.pose
        self.goal = (p.position.x, p.position.y, wrap_angle(_yaw(p.orientation)))
        self.goal_id += 1
        self.state = "moving"
        self.settled_since = None
        self.arrived_at = None
        penetration = self.geometry.footprint_penetration(
            self.goal[0], self.goal[1], self.goal[2], self.spec.footprint_half_x, self.spec.footprint_half_y)
        if penetration > 0.0:
            self.get_logger().warn(f"goal {self.goal} puts the footprint {penetration:.3f} m into a forbidden region")
        elif -penetration < self.goal_margin:
            # Training goals keep this clearance; closer goals risk touching with the localization error.
            self.get_logger().warn(f"goal {self.goal} leaves only {-penetration:.3f} m to a forbidden region "
                                   f"(trained with >= {self.goal_margin:.2f} m)")
        self.get_logger().info(f"goal {self.goal_id}: ({self.goal[0]:.3f}, {self.goal[1]:.3f}, "
                               f"{math.degrees(self.goal[2]):.1f} deg)")
        self.publish_status(force=True)

    def on_cancel(self, _msg):
        self.goal = None
        self.state = "idle"
        self.publish_stop()
        self.publish_status(force=True)

    def publish_stop(self):
        self.prev_action = [0.0, 0.0, 0.0]
        self.cmd_pub.publish(Twist())

    def errors(self):
        pose = self.builder.latest
        if pose is None or self.goal is None:
            return None, None
        return math.hypot(self.goal[0] - pose.x, self.goal[1] - pose.y), abs(wrap_angle(self.goal[2] - pose.yaw))

    def on_tick(self):
        if self.goal is None:
            return
        now = self.now()
        pose = self.builder.latest
        if pose is None or now - pose.stamp > self.max_pose_age:
            if self.state != "pose_lost":
                self.get_logger().warn("no fresh localization pose: stopping")
            self.state = "pose_lost"
            self.publish_stop()
            self.publish_status()
            return
        if self.state == "pose_lost":
            self.state = "moving"

        dist, yaw_err = self.errors()
        vx, vy, wz = self.builder.estimate_velocity()
        slow = math.hypot(vx, vy) < self.arrival_speed and abs(wz) < 3.0 * self.arrival_speed
        inside = dist < self.tol_xy and yaw_err < self.tol_yaw

        if self.state == "arrived" and self.hold_mode == "stop":
            if dist > self.resume_factor * self.tol_xy or yaw_err > self.resume_factor * self.tol_yaw:
                self.state = "moving"
                self.settled_since = None
            else:
                self.publish_stop()
                self.publish_status()
                return

        if inside:
            self.settled_since = self.settled_since if self.settled_since is not None else now
            if now - self.settled_since >= self.hold_s and slow and self.state != "arrived":
                self.state = "arrived"
                self.arrived_at = now
                self.get_logger().info(f"goal {self.goal_id} reached: {dist * 1000:.1f} mm, "
                                       f"{math.degrees(yaw_err):.2f} deg (localization estimate)")
                self.publish_status(force=True)
                if self.hold_mode == "stop":
                    self.publish_stop()
                    return
        else:
            self.settled_since = None

        obs = self.builder.build(now, self.goal[0], self.goal[1], self.goal[2], self.prev_action, self.geometry)
        action = self.policy.act(obs)
        self.prev_action = [float(a) for a in action]
        vx_cmd, vy_cmd, wz_cmd = action_to_twist(action, self.spec)
        twist = Twist()
        twist.linear.x = vx_cmd * self.speed_scale
        twist.linear.y = vy_cmd * self.speed_scale
        twist.angular.z = wz_cmd * self.speed_scale
        self.cmd_pub.publish(twist)
        self.publish_status()

    def publish_status(self, force=False):
        now = self.now()
        if not force and now - self.last_status < 0.2:
            return
        self.last_status = now
        dist, yaw_err = self.errors()
        pose = self.builder.latest
        msg = {
            "state": self.state,
            "goal_id": self.goal_id,
            "goal": list(self.goal) if self.goal else None,
            "distance_m": dist,
            "yaw_error_rad": yaw_err,
            "pose_age_s": (now - pose.stamp) if pose else None,
            "arrived_time": self.arrived_at,
            "time": now,
        }
        self.status_pub.publish(String(data=json.dumps(msg)))


def main():
    rclpy.init()
    node = RlNavNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.publish_stop()
        except Exception:  # noqa: BLE001 - the context may already be shut down
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
