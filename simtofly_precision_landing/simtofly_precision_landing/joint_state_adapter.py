import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class JointStateAdapter(Node):
    def __init__(self):
        super().__init__("simtofly_gimbal_joint_state_adapter")
        self.declare_parameter("input_topic", "/world/iris_runway/model/iris_with_gimbal/model/gimbal/joint_state")
        self.declare_parameter("output_topic", "/joint_states")
        self.declare_parameter("input_names", ["yaw_joint", "roll_joint", "pitch_joint"])
        self.declare_parameter("output_names", ["gimbal_yaw_joint", "gimbal_roll_joint", "gimbal_pitch_joint"])
        self.declare_parameter("queue_depth", 50)
        src = list(self.get_parameter("input_names").value)
        dst = list(self.get_parameter("output_names").value)
        if not src or len(src) != len(dst) or len(set(src)) != len(src) or len(set(dst)) != len(dst):
            raise ValueError("input_names/output_names must be unique, equal-length, nonempty lists")
        self.mapping = dict(zip(src, dst))
        depth = int(self.get_parameter("queue_depth").value)
        if depth < 1:
            raise ValueError("queue_depth must be positive")
        self.publisher = self.create_publisher(JointState, self.get_parameter("output_topic").value, depth)
        self.subscription = self.create_subscription(JointState, self.get_parameter("input_topic").value, self.callback, qos_profile_sensor_data)

    def callback(self, msg):
        indices = {name: i for i, name in enumerate(msg.name)}
        if len(indices) != len(msg.name) or any(name not in indices for name in self.mapping):
            self.get_logger().warning("JointState has duplicate names or is missing configured joints.")
            return
        if any(indices[name] >= len(msg.position) for name in self.mapping):
            self.get_logger().warning("JointState position array is incomplete.")
            return
        out = JointState()
        out.header = msg.header
        for source, target in self.mapping.items():
            i = indices[source]
            out.name.append(target)
            out.position.append(msg.position[i])
            if len(msg.velocity) > i:
                out.velocity.append(msg.velocity[i])
            if len(msg.effort) > i:
                out.effort.append(msg.effort[i])
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = JointStateAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
