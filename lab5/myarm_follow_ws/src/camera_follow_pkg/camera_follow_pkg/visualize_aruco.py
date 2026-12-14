import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker
import numpy as np


class ArucoVisualizer(Node):
    def __init__(self):
        super().__init__("aruco_visualizer")

        # Publisher for RViz Marker
        self.marker_publisher = self.create_publisher(
            Marker,
            "/marker",
            1
        )

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Marker size
        self.declare_parameter("marker_length", 0.1)
        self.marker_length = self.get_parameter("marker_length").value

        # Timer to periodically publish marker and TF
        self.create_timer(0.1, self.publish_marker_and_tf)

    def publish_marker_and_tf(self):
        # Static pose at origin
        tvec = np.array([0.0, 0.0, 0.0])
        q = np.array([0.0, 0.0, 0.0, 1.0])  # identity quaternion

        # Publish TF
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "camera_link"
        t.child_frame_id = "aruco_marker"

        t.transform.translation.x = float(tvec[0])
        t.transform.translation.y = float(tvec[1])
        t.transform.translation.z = float(tvec[2])

        t.transform.rotation.x = float(q[0])
        t.transform.rotation.y = float(q[1])
        t.transform.rotation.z = float(q[2])
        t.transform.rotation.w = float(q[3])

        self.tf_broadcaster.sendTransform(t)

        # Publish Marker
        marker = Marker()
        marker.header.stamp = t.header.stamp
        marker.header.frame_id = "camera_link"

        marker.ns = "aruco_marker"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.x = float(tvec[0])
        marker.pose.position.y = float(tvec[1])
        marker.pose.position.z = float(tvec[2])

        marker.pose.orientation.x = float(q[0])
        marker.pose.orientation.y = float(q[1])
        marker.pose.orientation.z = float(q[2])
        marker.pose.orientation.w = float(q[3])

        marker.scale.x = self.marker_length
        marker.scale.y = self.marker_length
        marker.scale.z = 0.001

        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        self.marker_publisher.publish(marker)


def main(args = None):
    try:
        rclpy.init(args = args)
        node = ArucoVisualizer()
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
