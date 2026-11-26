"""Auto-labels frames (HSV color -> class) and writes a YOLO-format dataset."""
import os
import random

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from .common import NAMES

# OpenCV hue ranges (0-179) per class id: red, green, blue, yellow
HUES = {0: [(0, 8), (172, 179)], 1: [(45, 80)], 2: [(100, 130)], 3: [(20, 35)]}


class Collector(Node):
    def __init__(self):
        super().__init__('dataset_collector')
        self.declare_parameter('out_dir', '/data/dataset')
        self.declare_parameter('max_images', 1500)
        self.declare_parameter('interval_s', 0.6)    # sim seconds between saved frames
        self.declare_parameter('min_area', 250)      # px^2
        self.declare_parameter('val_ratio', 0.15)

        g = self.get_parameter
        self.out = g('out_dir').value
        self.max = g('max_images').value
        self.interval = g('interval_s').value
        self.min_area = g('min_area').value
        self.val_ratio = g('val_ratio').value

        for kind in ('images', 'labels'):
            for split in ('train', 'val'):
                os.makedirs(f'{self.out}/{kind}/{split}', exist_ok=True)
        names = '\n'.join(f'  {i}: {n}' for i, n in enumerate(NAMES))
        with open(f'{self.out}/data.yaml', 'w') as f:
            f.write(f'path: {self.out}\ntrain: images/train\nval: images/val\nnames:\n{names}\n')

        self.count = sum(len(os.listdir(f'{self.out}/images/{s}')) for s in ('train', 'val'))
        self.last_t = -1e9
        self.done = False
        self.create_subscription(Image, '/camera/image', self.cb, 5)
        self.get_logger().info(f'Collecting into {self.out} (have {self.count}/{self.max})')

    def cb(self, msg):
        if self.done:
            return
        if self.count >= self.max:
            self.done = True
            self.get_logger().info('Reached max_images, stopping collection.')
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t - self.last_t < self.interval:
            return
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        H, W = rgb.shape[:2]
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)

        labels, touching = [], False
        for cid, ranges in HUES.items():
            mask = np.zeros((H, W), np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, np.array((lo, 110, 60), np.uint8),
                                    np.array((hi, 255, 255), np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                area = cv2.contourArea(c)
                if area < self.min_area * 0.2:
                    continue
                x, y, w, h = cv2.boundingRect(c)
                if x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1:
                    touching = True      # partially visible object: skip whole frame
                    continue
                if area >= self.min_area:
                    labels.append(f'{cid} {(x + w / 2) / W:.6f} {(y + h / 2) / H:.6f} '
                                  f'{w / W:.6f} {h / H:.6f}')
        if touching or not labels:
            return

        self.last_t = t
        split = 'val' if random.random() < self.val_ratio else 'train'
        stem = f'{self.count:06d}'
        cv2.imwrite(f'{self.out}/images/{split}/{stem}.jpg', rgb[:, :, ::-1])
        with open(f'{self.out}/labels/{split}/{stem}.txt', 'w') as f:
            f.write('\n'.join(labels) + '\n')
        self.count += 1
        if self.count % 50 == 0:
            self.get_logger().info(f'{self.count}/{self.max} images')


def main():
    rclpy.init()
    node = Collector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
