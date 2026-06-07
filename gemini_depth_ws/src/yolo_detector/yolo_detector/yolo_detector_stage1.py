#!/usr/bin/env python3
import os
import threading

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

DEFAULT_MODEL_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/gemini_depth_ws/'
    'runs_detect/inspection_3class/weights/best.pt'
)


class YoloDetectorStage1Node(Node):
    def __init__(self):
        super().__init__('yolo_detector_stage1')

        self.declare_parameter('model_path', DEFAULT_MODEL_PATH)
        self.declare_parameter('target_class', 'cube')
        self.declare_parameter('confidence', 0.15)
        self.declare_parameter('imgsz', 1280)
        self.declare_parameter('show_window', True)

        self.model_path = self.get_parameter('model_path').value
        self.target_class = self.get_parameter('target_class').value
        self.conf_thresh = float(self.get_parameter('confidence').value)
        self.imgsz = int(self.get_parameter('imgsz').value)
        self.show_window = bool(self.get_parameter('show_window').value)

        self.rgb = None
        self.model = None
        self.model_error = None
        self._latest_boxes = []
        self._infer_lock = threading.Lock()
        self._infer_running = False

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(Image, '/camera/color/image_raw', self._rgb_cb, sensor_qos)

        if self.show_window:
            cv2.namedWindow('YOLO Stage1', cv2.WINDOW_NORMAL)
            cv2.resizeWindow('YOLO Stage1', 960, 540)

        threading.Thread(target=self._load_model, daemon=True).start()
        self.create_timer(1.0 / 30.0, self._display_loop)

        self.get_logger().info('Stage1 节点已启动：仅做 cube 检测与窗口显示')
        self.get_logger().info(f'target_class={self.target_class} conf={self.conf_thresh:.2f} imgsz={self.imgsz}')

    def _load_model(self):
        try:
            from ultralytics import YOLO

            self.model = YOLO(self.model_path)
            dummy = np.zeros((480, 640, 3), dtype=np.uint8)
            self.model(dummy, imgsz=self.imgsz, conf=self.conf_thresh, verbose=False)
            self.get_logger().info(f'模型加载成功，类别: {self.model.names}')
        except Exception as exc:
            self.model_error = str(exc)
            self.get_logger().error(f'模型加载失败: {exc}')

    def _rgb_cb(self, msg):
        frame = self._decode_image(msg)
        if frame is None:
            return
        self.rgb = frame
        self._trigger_infer()

    def _decode_image(self, msg):
        try:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            return img.copy()
        except Exception:
            return None

    def _trigger_infer(self):
        if self.model is None or self.rgb is None:
            return
        with self._infer_lock:
            if self._infer_running:
                return
            self._infer_running = True
        frame = self.rgb.copy()
        threading.Thread(target=self._run_infer, args=(frame,), daemon=True).start()

    def _run_infer(self, frame):
        try:
            results = self.model(frame, imgsz=self.imgsz, conf=self.conf_thresh, verbose=False)
            boxes = []
            for box in results[0].boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                conf = float(box.conf[0])
                cls_name = self.model.names[int(box.cls[0])]
                if cls_name != self.target_class:
                    continue
                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2
                boxes.append({
                    'x1': x1,
                    'y1': y1,
                    'x2': x2,
                    'y2': y2,
                    'conf': conf,
                    'cls_name': cls_name,
                    'cx': cx,
                    'cy': cy,
                })
            self._latest_boxes = boxes
        finally:
            with self._infer_lock:
                self._infer_running = False

    def _display_loop(self):
        if self.rgb is None:
            return

        display = self.rgb.copy()

        if self.model is None:
            msg = 'Loading YOLO model...'
            if self.model_error:
                msg = 'Model load failed'
            cv2.putText(display, msg, (20, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
            if self.model_error:
                cv2.putText(display, self.model_error[:70], (20, 85),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        else:
            for box in self._latest_boxes:
                x1, y1, x2, y2 = box['x1'], box['y1'], box['x2'], box['y2']
                conf = box['conf']
                cls_name = box['cls_name']
                cx, cy = box['cx'], box['cy']

                cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.circle(display, (cx, cy), 4, (0, 255, 0), -1)
                cv2.putText(display, f'{cls_name} {conf:.2f}',
                            (x1, max(y1 - 8, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        status = (
            f'model: {"ready" if self.model is not None else "loading"}  '
            f'target: {self.target_class}  '
            f'boxes: {len(self._latest_boxes)}  '
            f'conf>={self.conf_thresh:.2f}  imgsz={self.imgsz}'
        )
        cv2.putText(display, status, (10, display.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        if self.show_window:
            cv2.imshow('YOLO Stage1', display)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                rclpy.shutdown()
            elif key == ord('s'):
                fname = f'/tmp/capture_{int(self.get_clock().now().nanoseconds)}.jpg'
                cv2.imwrite(fname, display)
                self.get_logger().info(f'截图保存: {fname}')


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorStage1Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
