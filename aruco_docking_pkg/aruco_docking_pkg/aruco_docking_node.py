import cv2
import cv2.aruco as aruco
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge


class ArucoDockingNode(Node):
    def __init__(self):
        super().__init__('aruco_docking_node')

        self.bridge = CvBridge()

        self.marker_id = 0
        self.target_found = False
        self.docked = False

        aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        aruco_params = aruco.DetectorParameters()
        self.detector = aruco.ArucoDetector(aruco_dict, aruco_params)

        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(0.1, self.publish_velocity)

        self.latest_twist = Twist()
        self.new_command = False

        self.get_logger().info('ArucoDockingNode started, searching for marker ID %d' % self.marker_id)

    def image_callback(self, msg):
        try:
            bgr_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error('CvBridge conversion failed: %s' % str(e))
            return

        gray_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2GRAY)

        corners, ids, _ = self.detector.detectMarkers(gray_image)

        self.target_found = False
        twist = Twist()

        if ids is not None:
            for i, marker_id in enumerate(ids.flatten()):
                if marker_id != self.marker_id:
                    continue

                marker_corners = corners[i][0]

                center_x = float(np.mean(marker_corners[:, 0]))
                center_y = float(np.mean(marker_corners[:, 1]))
                center = (int(center_x), int(center_y))

                perimeter = cv2.arcLength(marker_corners, True)

                image_width = bgr_image.shape[1]
                horizontal_error = center_x - image_width / 2.0

                twist.angular.z = 0.002 * horizontal_error

                if perimeter < 380.0:
                    twist.linear.x = 0.1
                    self.docked = False
                elif perimeter > 420.0:
                    twist.linear.x = -0.05
                    self.docked = False
                elif not self.docked:
                    twist.linear.x = 0.0
                    self.docked = True
                    self.get_logger().info('Docking achieved: marker ID %d in docking zone' % self.marker_id)
                else:
                    twist.linear.x = 0.0

                self.target_found = True

                cv2.polylines(bgr_image, [marker_corners.astype(np.int32)], True, (0, 255, 0), 2)
                cv2.circle(bgr_image, center, 5, (0, 0, 255), -1)

                self.get_logger().info(
                    'Marker %d found | center=(%.0f, %.0f) | perimeter=%.0f px | '
                    'linear.x=%.2f | angular.z=%.2f'
                    % (marker_id, center_x, center_y, perimeter, twist.linear.x, twist.angular.z)
                )
                break

        if not self.target_found:
            twist.angular.z = 0.15
            self.get_logger().info('Marker ID %d lost, searching...' % self.marker_id)

        self.latest_twist = twist
        self.new_command = True

        cv2.imshow('Aruco Docking Feed', bgr_image)
        cv2.waitKey(1)

    def publish_velocity(self):
        if not self.new_command:
            return
        self.cmd_vel_pub.publish(self.latest_twist)
        self.new_command = False

    def shutdown(self):
        self.get_logger().info('Shutting down ArucoDockingNode')
        self.subscription.destroy()
        self.timer.destroy()
        self.cmd_vel_pub.destroy()
        cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)

    node = ArucoDockingNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
