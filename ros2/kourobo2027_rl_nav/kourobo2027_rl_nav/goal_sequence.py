"""Sends a sequence of goals to kourobo2027_rl_nav and logs when each was sent and reached (evaluation).

    ros2 run kourobo2027_rl_nav goal_sequence --ros-args -p goals_file:=goals.json -p output:=events.csv

goals.json: [[x, y, yaw_rad], ...] in the map frame. A goal is abandoned after timeout_s.
"""
import csv
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class GoalSequence(Node):
    def __init__(self):
        super().__init__("rl_nav_goal_sequence",
                         parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.declare_parameter("goals_file", "goals.json")
        self.declare_parameter("output", "goal_events.csv")
        self.declare_parameter("timeout_s", 15.0)
        self.declare_parameter("pause_s", 1.0)
        self.declare_parameter("goal_topic", "/rl_nav/goal")
        self.declare_parameter("status_topic", "/rl_nav/status")
        with open(self.get_parameter("goals_file").value, encoding="utf-8") as f:
            self.goals = json.load(f)
        self.timeout = float(self.get_parameter("timeout_s").value)
        self.pause = float(self.get_parameter("pause_s").value)
        self.pub = self.create_publisher(PoseStamped, self.get_parameter("goal_topic").value, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, self.get_parameter("status_topic").value, self.on_status, latched)
        self.file = open(self.get_parameter("output").value, "w", newline="", encoding="utf-8")
        self.csv = csv.writer(self.file)
        self.csv.writerow(["index", "goal_x", "goal_y", "goal_yaw", "sent_time", "arrived_time", "result",
                           "est_distance_m", "est_yaw_error_rad"])
        self.index = -1
        self.sent_time = None
        self.next_time = None
        self.status = None
        self.finished = False
        self.create_timer(0.05, self.on_tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def send(self):
        x, y, yaw = self.goals[self.index]
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.z = math.sin(0.5 * yaw)
        msg.pose.orientation.w = math.cos(0.5 * yaw)
        self.pub.publish(msg)
        self.sent_time = self.now()
        self.get_logger().info(f"goal {self.index + 1}/{len(self.goals)}: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)")

    def log(self, result):
        x, y, yaw = self.goals[self.index]
        s = self.status or {}
        arrived = s.get("arrived_time") if result == "arrived" else None
        self.csv.writerow([self.index, x, y, yaw, f"{self.sent_time:.4f}", f"{arrived:.4f}" if arrived else "",
                           result, s.get("distance_m"), s.get("yaw_error_rad")])
        self.file.flush()

    def on_tick(self):
        now = self.now()
        if now <= 0.0 or self.finished:
            return
        if self.index < 0 or (self.next_time is not None and now >= self.next_time):
            self.index += 1
            self.next_time = None
            if self.index >= len(self.goals):
                self.finished = True
                return
            self.status = None
            self.send()
            return
        if self.next_time is not None:
            return
        s = self.status
        sent_ok = s is not None and s.get("goal") is not None and \
            abs(s["goal"][0] - self.goals[self.index][0]) < 1e-6 and abs(s["goal"][1] - self.goals[self.index][1]) < 1e-6
        if sent_ok and s.get("state") == "arrived":
            self.log("arrived")
            self.next_time = now + self.pause
        elif now - self.sent_time > self.timeout:
            self.log("timeout")
            self.next_time = now + self.pause


def main():
    rclpy.init()
    node = GoalSequence()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.file.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
