#!/usr/bin/env python3
"""Calibrated, co-located OakD-Lite Gazebo cameras only; no flight outputs.

Both SDF sensors have identical pose and no distortion. Their FOVs differ,
so map rays with K_depth * inverse(K_rgb), never by resolution ratio alone.
Depth is optical-axis Z, not Euclidean range to the model origin.
"""
import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo
from depth_distance_node import DepthDistanceNode


def map_pixel(u, v, rgb_k, depth_k):
    return (depth_k[0] * (u - rgb_k[2]) / rgb_k[0] + depth_k[2],
            depth_k[4] * (v - rgb_k[5]) / rgb_k[4] + depth_k[5])


class CalibratedDepthNode(DepthDistanceNode):
    def __init__(self):
        super().__init__()
        self.rgb_info = self.depth_info = None
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_rgb_info, 10)
        self.create_subscription(CameraInfo, '/depth/camera_info', self.on_depth_info, 10)

    @staticmethod
    def valid_info(msg):
        return (msg.width > 0 and msg.height > 0 and msg.k[0] > 0 and msg.k[4] > 0
                and np.all(np.isfinite(msg.k)) and not any(abs(x) > 1e-9 for x in msg.d))

    def on_rgb_info(self, msg):
        if self.valid_info(msg):
            self.rgb_info = msg

    def on_depth_info(self, msg):
        if self.valid_info(msg):
            self.depth_info = msg

    def calculate_distance(self, msg, bbox):
        if self.rgb_info is None or self.depth_info is None:
            return -1.0
        rgb, dep = self.rgb_info, self.depth_info
        if (rgb.header.frame_id.rsplit('/', 1)[0] != dep.header.frame_id.rsplit('/', 1)[0]
                or not rgb.header.frame_id.endswith('/IMX214')
                or not dep.header.frame_id.endswith('/StereoOV7251')
                or msg.header.frame_id != dep.header.frame_id):
            return -1.0
        if (msg.width, msg.height) != (dep.width, dep.height):
            return -1.0
        x1, y1, x2, y2 = bbox
        if not (0 <= x1 < x2 <= rgb.width and 0 <= y1 < y2 <= rgb.height):
            return -1.0
        self.fx_rgb, self.fy_rgb = rgb.k[0], rgb.k[4]
        self.cx_rgb, self.cy_rgb = rgb.k[2], rgb.k[5]
        self.fx_depth, self.fy_depth = dep.k[0], dep.k[4]
        self.cx_depth, self.cy_depth = dep.k[2], dep.k[5]
        return super().calculate_distance(msg, bbox)


def main():
    rclpy.init()
    node = CalibratedDepthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
