#!/usr/bin/env python3

import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class CameraLocalizationNode(Node):
    def __init__(self):
        super().__init__('camera_localization')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('reference_image_path', '')
        self.declare_parameter('elevation_map_path', '')
        self.declare_parameter('output_topic', '/visual/camera_pose')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('meters_per_pixel', 1.0)
        self.declare_parameter('map_origin_x', 0.0)
        self.declare_parameter('map_origin_y', 0.0)
        self.declare_parameter('map_origin_z', 0.0)
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('search_radius_m', 100.0)
        self.declare_parameter('minimum_matches', 8)

        self.image_topic = self.get_parameter('image_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.meters_per_pixel = self.get_parameter('meters_per_pixel').value
        self.map_origin_x = self.get_parameter('map_origin_x').value
        self.map_origin_y = self.get_parameter('map_origin_y').value
        self.map_origin_z = self.get_parameter('map_origin_z').value
        self.search_radius_m = self.get_parameter('search_radius_m').value
        self.minimum_matches = self.get_parameter('minimum_matches').value
        self.previous_x = self.get_parameter('initial_x').value
        self.previous_y = self.get_parameter('initial_y').value

        reference_path = self.get_parameter('reference_image_path').value
        elevation_path = self.get_parameter('elevation_map_path').value
        self.reference_image = cv2.imread(reference_path, cv2.IMREAD_GRAYSCALE)
        self.elevation_map = cv2.imread(
            elevation_path, cv2.IMREAD_UNCHANGED)

        self.bridge = CvBridge()
        self.camera_matrix = None
        self.distortion = None
        self.orb = cv2.ORB_create(nfeatures=1500)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)

        self.map_keypoints, self.map_descriptors = (
            self.orb.detectAndCompute(self.reference_image, None)
        )

        self.pose_publisher = self.create_publisher(
            PoseStamped, self.output_topic, 10)
        self.camera_info_subscriber = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            10,
        )
        self.image_subscriber = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10,
        )

    def camera_info_callback(self, msg):
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if len(msg.d) > 0:
            self.distortion = np.array(msg.d, dtype=np.float64)
        else:
            self.distortion = np.zeros(5, dtype=np.float64)

    def map_pixel_to_point(self, pixel_x, pixel_y):
        image_height, image_width = self.reference_image.shape
        x_pixel = int(round(pixel_x))
        y_pixel = int(round(pixel_y))

        if x_pixel < 0 or x_pixel >= image_width:
            return None
        if y_pixel < 0 or y_pixel >= image_height:
            return None

        map_x = self.map_origin_x + x_pixel * self.meters_per_pixel
        map_y = (
            self.map_origin_y
            + (image_height - 1 - y_pixel) * self.meters_per_pixel
        )
        map_z = float(self.elevation_map[y_pixel, x_pixel])
        map_z = map_z - self.map_origin_z

        return [map_x, map_y, map_z]

    def image_callback(self, msg):
        if self.camera_matrix is None:
            return

        image = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='mono8')
        image_keypoints, image_descriptors = (
            self.orb.detectAndCompute(image, None)
        )
        if image_descriptors is None or self.map_descriptors is None:
            return

        pairs = self.matcher.knnMatch(
            image_descriptors, self.map_descriptors, k=2)
        image_points = []
        map_points = []
        ratio = 0.75

        for pair in pairs:
            if len(pair) < 2:
                continue

            best_match, second_match = pair
            if best_match.distance >= ratio * second_match.distance:
                continue

            map_pixel = self.map_keypoints[best_match.trainIdx].pt
            map_point = self.map_pixel_to_point(map_pixel[0], map_pixel[1])
            if map_point is None:
                continue

            distance = math.hypot(
                map_point[0] - self.previous_x,
                map_point[1] - self.previous_y,
            )
            if distance > self.search_radius_m:
                continue

            image_points.append(
                image_keypoints[best_match.queryIdx].pt)
            map_points.append(map_point)

        if len(image_points) < self.minimum_matches:
            return

        image_points = np.array(image_points, dtype=np.float32)
        map_points = np.array(map_points, dtype=np.float32)

        found_pose, rotation_vector, translation, inliers = (
            cv2.solvePnPRansac(
                map_points,
                image_points,
                self.camera_matrix,
                self.distortion,
                iterationsCount=100,
                reprojectionError=4.0,
                confidence=0.99,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )
        )
        if not found_pose or inliers is None:
            return
        if len(inliers) < self.minimum_matches:
            return

        camera_rotation_map, _ = cv2.Rodrigues(rotation_vector)
        map_rotation_camera = camera_rotation_map.T
        camera_position_map = (
            -map_rotation_camera @ translation.reshape(3)
        )
        quaternion = self.rotation_to_quaternion(map_rotation_camera)

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.map_frame
        pose.pose.position.x = float(camera_position_map[0])
        pose.pose.position.y = float(camera_position_map[1])
        pose.pose.position.z = float(camera_position_map[2])
        pose.pose.orientation.x = quaternion[0]
        pose.pose.orientation.y = quaternion[1]
        pose.pose.orientation.z = quaternion[2]
        pose.pose.orientation.w = quaternion[3]

        self.pose_publisher.publish(pose)
        self.previous_x = float(camera_position_map[0])
        self.previous_y = float(camera_position_map[1])

    @staticmethod
    def rotation_to_quaternion(rotation):
        trace = float(np.trace(rotation))

        if trace > 0.0:
            scale = math.sqrt(trace + 1.0) * 2.0
            w = 0.25 * scale
            x = (rotation[2, 1] - rotation[1, 2]) / scale
            y = (rotation[0, 2] - rotation[2, 0]) / scale
            z = (rotation[1, 0] - rotation[0, 1]) / scale
        elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
            scale = math.sqrt(
                1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]
            ) * 2.0
            w = (rotation[2, 1] - rotation[1, 2]) / scale
            x = 0.25 * scale
            y = (rotation[0, 1] + rotation[1, 0]) / scale
            z = (rotation[0, 2] + rotation[2, 0]) / scale
        elif rotation[1, 1] > rotation[2, 2]:
            scale = math.sqrt(
                1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]
            ) * 2.0
            w = (rotation[0, 2] - rotation[2, 0]) / scale
            x = (rotation[0, 1] + rotation[1, 0]) / scale
            y = 0.25 * scale
            z = (rotation[1, 2] + rotation[2, 1]) / scale
        else:
            scale = math.sqrt(
                1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]
            ) * 2.0
            w = (rotation[1, 0] - rotation[0, 1]) / scale
            x = (rotation[0, 2] + rotation[2, 0]) / scale
            y = (rotation[1, 2] + rotation[2, 1]) / scale
            z = 0.25 * scale

        return (x, y, z, w)


def main(args=None):
    rclpy.init(args=args)
    node = CameraLocalizationNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
