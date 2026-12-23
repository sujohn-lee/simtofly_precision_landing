import math
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from mavros_msgs.msg import LandingTarget


class LandingTargetPublisher:
    """Thin publisher. Input coordinates must already be in the selected MAVLink frame."""
    def __init__(self, node: Node, topic="/mavros/landing_target/raw", target_num=0):
        self.node = node
        self.target_num = int(target_num)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = node.create_publisher(LandingTarget, topic, qos)
        self.publish_count = 0
        self.reject_count = 0

    def publish_position(self, stamp, frame, position, orientation=None):
        try:
            x, y, z = map(float, position)
            if not all(math.isfinite(v) for v in (x, y, z)):
                raise ValueError("non-finite position")
            msg = LandingTarget()
            msg.header.stamp = stamp
            msg.target_num = self.target_num
            msg.frame = int(frame)
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
            if orientation is not None:
                q = tuple(map(float, orientation))
                if len(q) != 4 or not all(math.isfinite(v) for v in q):
                    raise ValueError("invalid quaternion")
                norm = math.sqrt(sum(v*v for v in q))
                if norm < 1e-9:
                    raise ValueError("zero quaternion")
                msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = (v/norm for v in q)
            else:
                msg.pose.orientation.w = 1.0
            msg.type = LandingTarget.VISION_FIDUCIAL
            self.publisher.publish(msg)
            self.publish_count += 1
            return True
        except (ValueError, TypeError, OverflowError):
            self.reject_count += 1
            return False
