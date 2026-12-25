#!/usr/bin/env python3
"""Lightweight vision node ("vision ready" robot): detects the red / green / blue
marker poles in the camera image with pure-numpy colour segmentation (no OpenCV or
cv_bridge needed).

Subscribes : /camera/image_raw  (sensor_msgs/Image, rgb8)
Publishes  : /vision/detections      (std_msgs/String, JSON list)
             /vision/image_annotated (sensor_msgs/Image, boxes drawn)
"""
import json
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

HFOV = 1.0856  # rad, matches the camera in model.sdf


class VisionDetector(Node):
    def __init__(self):
        super().__init__('vision_detector')
        self.declare_parameter('min_pixels', 150)
        self.declare_parameter('every_n', 2)
        self.min_pixels = self.get_parameter('min_pixels').value
        self.every_n = self.get_parameter('every_n').value
        self.n = 0
        self.pub_det = self.create_publisher(String, 'vision/detections', 10)
        self.pub_img = self.create_publisher(Image, 'vision/image_annotated', 5)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)

    @staticmethod
    def masks(img):
        r, g, b = (img[..., i].astype(np.int16) for i in range(3))
        return {
            'red': (r > 110) & (r > 2 * g) & (r > 2 * b),
            'green': (g > 90) & (g > 1.6 * r) & (g > 1.6 * b),
            'blue': (b > 110) & (b > 2 * r) & (b > 1.4 * g),
        }

    def on_image(self, msg):
        self.n += 1
        if self.n % self.every_n:
            return
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'unsupported encoding {msg.encoding}', throttle_duration_sec=10.0)
            return
        h, w = msg.height, msg.width
        arr = np.frombuffer(msg.data, np.uint8).reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3).copy()
        rgb = arr if msg.encoding == 'rgb8' else arr[..., ::-1]
        dets = []
        for name, m in self.masks(rgb).items():
            if int(m.sum()) < self.min_pixels:
                continue
            ys, xs = np.nonzero(m)
            x0, x1, y0, y1 = int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())
            bearing = -((xs.mean() - w / 2) / w) * HFOV   # + = left of robot
            dets.append({'color': name, 'pixels': int(m.sum()), 'bbox': [x0, y0, x1, y1],
                         'bearing_deg': round(math.degrees(bearing), 1)})
            col = {'red': (255, 0, 0), 'green': (0, 255, 0), 'blue': (0, 80, 255)}[name]
            if msg.encoding == 'bgr8':
                col = col[::-1]
            arr[y0:y0 + 3, x0:x1 + 1] = col
            arr[y1 - 2:y1 + 1, x0:x1 + 1] = col
            arr[y0:y1 + 1, x0:x0 + 3] = col
            arr[y0:y1 + 1, x1 - 2:x1 + 1] = col
        s = String()
        s.data = json.dumps(dets)
        self.pub_det.publish(s)
        if dets:
            self.get_logger().info('detected: ' + ', '.join(f"{d['color']} @ {d['bearing_deg']} deg" for d in dets),
                                   throttle_duration_sec=2.0)
        out = Image()
        out.header, out.height, out.width = msg.header, h, w
        out.encoding, out.is_bigendian, out.step = msg.encoding, msg.is_bigendian, w * 3
        out.data = arr.tobytes()
        self.pub_img.publish(out)


def main():
    rclpy.init()
    node = VisionDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
