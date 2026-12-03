"""ROS 2 Jazzy adapters. Read README.txt for runtime scope and limitations."""
import json
import time

import rclpy
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

from .policy import Proposal, ProposalGate


def latest_qos(reliability):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=reliability, durability=DurabilityPolicy.VOLATILE)


def require_system_time(node):
    if node.get_parameter("use_sim_time").value:
        raise RuntimeError("This example requires use_sim_time=false on all nodes")


class ProposalSource(Node):
    def __init__(self):
        super().__init__("proposal_source")
        require_system_time(self)
        self.declare_parameter("mode", "timeline")
        self.mode = self.get_parameter("mode").value
        if self.mode not in ("timeline", "normal"):
            raise ValueError("mode must be timeline or normal (restart to change it)")
        self.publisher = self.create_publisher(TwistStamped, "proposal", latest_qos(ReliabilityPolicy.BEST_EFFORT))
        self.started = time.monotonic()
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.1, self.publish_proposal, clock=self.steady)
        self.previous_phase = None

    def publish_proposal(self):
        elapsed = time.monotonic() - self.started
        phase = "normal"
        if self.mode == "timeline":
            if 2 <= elapsed < 4:
                phase = "old_timestamp"
            elif 4 <= elapsed < 6 or elapsed >= 8:
                phase = "silence"
        if phase != self.previous_phase:
            self.get_logger().info("source phase=" + phase)
            self.previous_phase = phase
        if phase == "silence":
            return
        now = self.get_clock().now()
        stamp_ns = now.nanoseconds - (1_000_000_000 if phase == "old_timestamp" else 0)
        message = TwistStamped()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        message.header.frame_id = "base_link"
        message.twist.linear.x = 0.2
        message.twist.angular.z = 0.1
        self.publisher.publish(message)


class ProposalGuard(Node):
    def __init__(self):
        super().__init__("proposal_guard")
        require_system_time(self)
        self.policy = ProposalGate()
        self.subscriber = self.create_subscription(TwistStamped, "proposal", self.receive,
                                                  latest_qos(ReliabilityPolicy.BEST_EFFORT))
        self.output_publisher = self.create_publisher(TwistStamped, "accepted_twist",
                                                    latest_qos(ReliabilityPolicy.RELIABLE))
        self.status_publisher = self.create_publisher(String, "guard_status",
                                                    latest_qos(ReliabilityPolicy.RELIABLE))
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.publish_decision, clock=self.steady)

    def receive(self, message):
        stamp = message.header.stamp
        twist = message.twist
        proposal = Proposal(stamp.sec * 1_000_000_000 + stamp.nanosec,
                            message.header.frame_id, twist.linear.x, twist.angular.z,
                            (twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y))
        self.policy.receive(proposal, self.get_clock().now().nanoseconds, time.monotonic())

    def publish_decision(self):
        now = self.get_clock().now()
        decision = self.policy.output(now.nanoseconds, time.monotonic())
        message = TwistStamped()
        message.header.stamp = now.to_msg()  # Output time, not the input's acquisition time.
        message.header.frame_id = "base_link"
        message.twist.linear.x, message.twist.angular.z = decision.linear_x, decision.angular_z
        self.output_publisher.publish(message)
        status = String()
        status.data = json.dumps({"reason": decision.reason, "linear_x": decision.linear_x,
                                  "angular_z": decision.angular_z}, sort_keys=True)
        self.status_publisher.publish(status)


class DecisionObserver(Node):
    def __init__(self):
        super().__init__("decision_observer")
        require_system_time(self)
        self.previous = None
        self.subscription = self.create_subscription(String, "guard_status", self.observe,
                                                     latest_qos(ReliabilityPolicy.RELIABLE))

    def observe(self, message):
        if message.data != self.previous:
            self.get_logger().info(message.data)
            self.previous = message.data


def spin_node(node_class, args=None):
    rclpy.init(args=args)
    node, executor = None, SingleThreadedExecutor()
    try:
        node = node_class()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def source_main(args=None):
    spin_node(ProposalSource, args)


def guard_main(args=None):
    spin_node(ProposalGuard, args)


def observer_main(args=None):
    spin_node(DecisionObserver, args)
