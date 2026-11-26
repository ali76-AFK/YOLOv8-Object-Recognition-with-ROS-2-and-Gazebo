"""YOLOv8 detector: image -> Detection2DArray + annotated image + belt-plane position."""
import os

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from ultralytics import YOLO
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class Detector(Node):
    def __init__(self):
        super().__init__('yolo_detector')
        self.declare_parameter('model', '/data/runs/conveyor/weights/best.pt')
        self.declare_parameter('conf', 0.4)
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('cam_xyz', [0.0, 0.0, 1.0])   # camera position in world
        self.declare_parameter('object_z', 0.13)             # assumed object center height

        path = self.get_parameter('model').value
        if not os.path.exists(path):
            self.get_logger().warn(
                f'{path} not found, falling back to pretrained yolov8n.pt '
                '(COCO classes: it will NOT recognize the conveyor shapes). Train first.')
            path = 'yolov8n.pt'
        self.model = YOLO(path)
        self.conf = self.get_parameter('conf').value
        self.imgsz = self.get_parameter('imgsz').value
        self.cam = self.get_parameter('cam_xyz').value
        self.obj_z = self.get_parameter('object_z').value
        self.k = None
        self.warned = False

        self.create_subscription(CameraInfo, '/camera/camera_info', self.info_cb, 1)
        self.create_subscription(Image, '/camera/image', self.image_cb, 1)
        self.det_pub = self.create_publisher(Detection2DArray, '/yolo/detections', 10)
        self.img_pub = self.create_publisher(Image, '/yolo/image_annotated', 1)

    def info_cb(self, msg):
        self.k = msg.k

    def image_cb(self, msg):
        if msg.encoding != 'rgb8':
            if not self.warned:
                self.get_logger().error(f'expected rgb8, got {msg.encoding}')
                self.warned = True
            return
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        bgr = np.ascontiguousarray(rgb[:, :, ::-1])
        res = self.model.predict(bgr, conf=self.conf, imgsz=self.imgsz, verbose=False)[0]

        out = Detection2DArray()
        out.header = msg.header
        out.header.frame_id = 'world'   # poses below are in the world frame
        for b in res.boxes:
            x1, y1, x2, y2 = b.xyxy[0].tolist()
            u, v = (x1 + x2) / 2, (y1 + y2) / 2
            det = Detection2D()
            det.header = out.header
            det.bbox.center.position.x = u
            det.bbox.center.position.y = v
            det.bbox.size_x = x2 - x1
            det.bbox.size_y = y2 - y1
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = res.names[int(b.cls[0])]
            hyp.hypothesis.score = float(b.conf[0])
            if self.k is not None:
                fx, cx, fy, cy = self.k[0], self.k[2], self.k[4], self.k[5]
                d = self.cam[2] - self.obj_z            # distance along optical axis
                hyp.pose.pose.position.x = self.cam[0] + (u - cx) * d / fx
                hyp.pose.pose.position.y = self.cam[1] - (v - cy) * d / fy
                hyp.pose.pose.position.z = self.obj_z
                hyp.pose.pose.orientation.w = 1.0
            det.results.append(hyp)
            out.detections.append(det)
        self.det_pub.publish(out)

        ann = res.plot()  # BGR
        img = Image()
        img.header = msg.header
        img.height, img.width = ann.shape[:2]
        img.encoding = 'rgb8'
        img.step = img.width * 3
        img.data = np.ascontiguousarray(ann[:, :, ::-1]).tobytes()
        self.img_pub.publish(img)


def main():
    rclpy.init()
    node = Detector()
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
