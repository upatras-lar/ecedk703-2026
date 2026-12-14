import numpy as np
import json
import cv2
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker
from camera_follow_pkg.math_utils import rot_to_quat


class GetArUcoPose(Node):
    def __init__(self):
        super().__init__("get_aruco_pose")

        self.subscription = self.create_subscription(
            Image, "/image_raw", self.image_callback, 10
        )

        self.marker_publisher = self.create_publisher(
            Marker, "/target_aruco_marker_viz", 10
        )

        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)

        # define aruco dictionary and marker_length parameter
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.declare_parameter("marker_length", 0.1)
        self.marker_length = self.get_parameter("marker_length").value

        # define aruco ids, for the base aruco and the target aruco
        self.declare_parameter("base_aruco_id", 0)
        self.declare_parameter("target_aruco_id", 1)
        self.base_aruco_id = self.get_parameter("base_aruco_id").value
        self.target_aruco_id = self.get_parameter("target_aruco_id").value

        # load camera parameters json file and get the proper parameters for the current camera
        with open("src/myarm_follow_pkg/myarm_follow_pkg/camera_params.json", "r") as f:
            data = json.load(f)
        camera_params_num = 6
        self.camera_matrix = np.array(
            data["camera_parameters"][str(camera_params_num)]["camera_matrix"]
        )
        self.dist_coeffs = np.array(
            data["camera_parameters"][str(camera_params_num)]["dist_coeffs"]
        )

        # aruco pose estimates after smoothing and parameters smoothing, alpha to control smoothing process
        self.filters = {
            self.base_aruco_id: {"t": None, "q": None},
            self.target_aruco_id: {"t": None, "q": None},
        }
        self.declare_parameter("smoothing", True)
        self.declare_parameter("alpha", 0.3)

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.detect_aruco(frame)

    def filter_pose(self, tvec, q, aruco_id):
        if not self.get_parameter("smoothing").value:  # do not apply filter
            return tvec, q

        alpha = self.get_parameter("alpha").value

        # initialization for the first time
        if self.filters[aruco_id]["t"] is None or self.filters[aruco_id]["q"] is None:
            self.filters[aruco_id]["t"] = tvec.copy()
            self.filters[aruco_id]["q"] = q.copy()
            return tvec, q

        # apply exponential moving average filter
        self.filters[aruco_id]["t"] = (1 - alpha) * self.filters[aruco_id]["t"] + alpha * tvec
        self.filtered_q = (1 - alpha) * self.filtered_q + alpha * q
        self.filtered_q /= np.linalg.norm(self.filtered_q)  # renormalize quaternion

        return self.filters[aruco_id]["t"], self.filters[aruco_id]["q"]

    def detect_aruco(self, frame):
        corners, ids, _ = cv2.aruco.detectMarkers(
            frame, self.aruco_dict, parameters=self.aruco_params
        )

        if ids is None:
            return

        for i, marker_id in enumerate(ids.flatten()):
            if marker_id != self.base_aruco_id and marker_id != self.target_aruco_id:
                continue

            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                [corners[i]],
                self.marker_length,
                self.camera_matrix,
                self.dist_coeffs,
            )

            # first detected aruco marker pose
            tvec = tvecs[0][0]
            rvec = rvecs[0][0]

            # calculate rotation matrix and convert it to quaternion
            R, _ = cv2.Rodrigues(rvec)
            q = rot_to_quat(R)

            # apply filter for smooth estimates
            tvec_filt, q_filt = self.filter_pose(tvec, q, marker_id)

            # construct the tf message based on the aruco id detected
            tf_msg = TransformStamped()
            tf_msg.header.stamp = self.get_clock().now().to_msg()
            tf_msg.header.frame_id = "camera_frame"
            if marker_id == self.base_aruco_id:
                tf_msg.child_frame_id = "base_aruco_frame"
            elif marker_id == self.target_aruco_id:
                tf_msg.child_frame_id = "target_aruco_frame"

            tf_msg.transform.translation.x = float(tvec_filt[0])
            tf_msg.transform.translation.y = float(tvec_filt[1])
            tf_msg.transform.translation.z = float(tvec_filt[2])

            tf_msg.transform.rotation.x = float(q_filt[0])
            tf_msg.transform.rotation.y = float(q_filt[1])
            tf_msg.transform.rotation.z = float(q_filt[2])
            tf_msg.transform.rotation.w = float(q_filt[3])

            self.tf_broadcaster.sendTransform(tf_msg)  # publish the tf message
            if marker_id == self.target_aruco_id:
                self.publish_marker(tf_msg, q_filt)

    def publish_marker(self, tf_msg):
        # construct the marker message
        marker = Marker()
        marker.header = tf_msg.header
        marker.ns = "target_aruco_frame"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position = tf_msg.transform.translation
        marker.pose.orientation = tf_msg.transform.rotation

        marker.scale.x = self.marker_length
        marker.scale.y = self.marker_length
        marker.scale.z = 0.002

        marker.color.r = 0.1
        marker.color.g = 0.9
        marker.color.b = 0.1
        marker.color.a = 1.0

        self.marker_publisher.publish(marker)  # publish the marker message


def main(args = None):
    try:
        rclpy.init(args = args)
        node = GetArUcoPose()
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
