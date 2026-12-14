import rclpy
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener


class FollowArUco(Node):
    def __init__(self):
        super().__init__("follow_aruco")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.ee_target_pub = self.create_publisher(
            PoseStamped, "/ee_target_pose", 10
        )

        self.timer = self.create_timer(0.05, self.control_loop)

    def control_loop(self):
        try:
            tf_myarmbase_aruco = self.tf_buffer.lookup_transform(
                "myarm_base_frame",
                "target_aruco_frame",
                self.get_clock().now(),  # rclpy.time.Time()
            )

        except Exception:
            return

        t_ba = np.array([
            tf_myarmbase_aruco.transform.translation.x,
            tf_myarmbase_aruco.transform.translation.y,
            tf_myarmbase_aruco.transform.translation.z,
        ])

        q_ba = tf_myarmbase_aruco.transform.rotation

        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = "myarm_base_frame"

        target.pose.position.x = float(t_ba[0])
        target.pose.position.y = float(t_ba[1])
        target.pose.position.z = float(t_ba[2])

        target.pose.orientation.x = float(q_ba[0])
        target.pose.orientation.y = float(q_ba[1])
        target.pose.orientation.z = float(q_ba[2])
        target.pose.orientation.w = float(q_ba[3])

        self.ee_target_pub.publish(target)


def main(args = None):
    try:
        rclpy.init(args = args)
        node = FollowArUco()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(e)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
