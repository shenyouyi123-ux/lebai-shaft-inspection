#!/usr/bin/env python3
"""
手动测试脚本：显示相机画面 + YOLO 识别框 + 相机坐标系 3D 坐标
- YOLO 推理在独立线程，不阻塞画面刷新
- imgsz=1280 提升小目标识别率
- 置信度降低到 0.15
"""
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
import cv2
import numpy as np
import threading
from ultralytics import YOLO

MODEL_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/gemini_depth_ws/'
    'runs_detect/inspection_3class/weights/best.pt'
)
CONFIDENCE = 0.15
IMGSZ = 1280  # 更大输入尺寸，小目标识别更准


class VisionTestNode(Node):
    def __init__(self):
        super().__init__('vision_test')

        self.rgb = None
        self.depth = None
        self.intrinsics = None
        self.model = None

        # 推理线程共享的最新结果
        self._latest_boxes = []
        self._infer_lock = threading.Lock()
        self._infer_running = False

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.create_subscription(Image, '/camera/color/image_raw', self._rgb_cb, qos)
        self.create_subscription(Image, '/camera/depth/image_raw', self._depth_cb, qos)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self._info_cb, qos)

        threading.Thread(target=self._load_model, daemon=True).start()

        # 显示定时器 30Hz，只负责画面渲染
        self.create_timer(1.0 / 30.0, self._display_loop)
        cv2.namedWindow('Vision Test', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Vision Test', 960, 540)
        print('[INFO] 节点启动，等待相机数据...')
        print('[INFO] 按 q 退出，按 s 截图保存')

    def _load_model(self):
        self.model = YOLO(MODEL_PATH)
        # 预热，避免第一帧推理慢
        dummy = np.zeros((480, 640, 3), dtype=np.uint8)
        self.model(dummy, imgsz=IMGSZ, conf=CONFIDENCE, verbose=False)
        print(f'[INFO] 模型加载完成，类别: {self.model.names}')

    def _rgb_cb(self, msg):
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        self.rgb = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
        # 有新帧就触发一次推理（如果上次推理已完成）
        self._trigger_infer()

    def _depth_cb(self, msg):
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
        self.depth = d.astype(np.float32)

    def _info_cb(self, msg):
        if self.intrinsics is None:
            self.intrinsics = {
                'fx': msg.k[0], 'fy': msg.k[4],
                'cx': msg.k[2], 'cy': msg.k[5]
            }
            print(f'[INFO] 内参: fx={msg.k[0]:.1f} fy={msg.k[4]:.1f} '
                  f'cx={msg.k[2]:.1f} cy={msg.k[5]:.1f}')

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
            results = self.model(frame, imgsz=IMGSZ, conf=CONFIDENCE, verbose=False)
            boxes = []
            for box in results[0].boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                conf = float(box.conf[0])
                cls_name = self.model.names[int(box.cls[0])]
                cx_px, cy_px = (x1 + x2) // 2, (y1 + y2) // 2
                coord = self._pixel_to_cam(cx_px, cy_px, x1, y1, x2, y2)
                boxes.append((x1, y1, x2, y2, conf, cls_name, cx_px, cy_px, coord))
            self._latest_boxes = boxes
        finally:
            with self._infer_lock:
                self._infer_running = False

    def _get_depth_mm_box(self, x1, y1, x2, y2):
        """用检测框内区域的深度中值，避免背景污染"""
        if self.depth is None:
            return None
        dh, dw = self.depth.shape
        rgb_h = self.rgb.shape[0] if self.rgb is not None else 480
        rgb_w = self.rgb.shape[1] if self.rgb is not None else 640

        # 框内中心 70% 区域（比之前更大，小框也能采到足够点）
        mx1 = int((x1 * 0.15 + x2 * 0.85) * dw / rgb_w)
        mx2 = int((x1 * 0.85 + x2 * 0.15) * dw / rgb_w)
        my1 = int((y1 * 0.15 + y2 * 0.85) * dh / rgb_h)
        my2 = int((y1 * 0.85 + y2 * 0.15) * dh / rgb_h)
        mx1, mx2 = sorted([max(0, mx1), min(dw - 1, mx2)])
        my1, my2 = sorted([max(0, my1), min(dh - 1, my2)])

        # 框太小时直接用整个框
        if mx2 - mx1 < 2 or my2 - my1 < 2:
            mx1 = max(0, int(x1 * dw / rgb_w))
            mx2 = min(dw - 1, int(x2 * dw / rgb_w))
            my1 = max(0, int(y1 * dh / rgb_h))
            my2 = min(dh - 1, int(y2 * dh / rgb_h))

        if mx2 <= mx1 or my2 <= my1:
            return None

        region = self.depth[my1:my2+1, mx1:mx2+1]
        # 工作距离 200~4000mm
        valid = region[(region > 200) & (region < 4000)]
        if len(valid) == 0:
            return None
        # 中值（比 percentile 15 更稳，小框时有效点本来就少）
        return float(np.median(valid))

    def _pixel_to_cam(self, u, v, x1=None, y1=None, x2=None, y2=None):
        if x1 is not None:
            depth_mm = self._get_depth_mm_box(x1, y1, x2, y2)
        else:
            depth_mm = self._get_depth_mm_box(u-10, v-10, u+10, v+10)
        if depth_mm is None or self.intrinsics is None:
            return None
        fx, fy = self.intrinsics['fx'], self.intrinsics['fy']
        cx, cy = self.intrinsics['cx'], self.intrinsics['cy']
        return (u - cx) * depth_mm / fx, (v - cy) * depth_mm / fy, depth_mm

    def _display_loop(self):
        if self.rgb is None:
            return
        display = self.rgb.copy()

        if self.model is None:
            cv2.putText(display, 'Loading YOLO model...', (20, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        else:
            for (x1, y1, x2, y2, conf, cls_name, cx_px, cy_px, coord) in self._latest_boxes:
                cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.circle(display, (cx_px, cy_px), 4, (0, 255, 0), -1)
                cv2.putText(display, f'{cls_name} {conf:.2f}',
                            (x1, max(y1 - 8, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                if coord is not None:
                    X, Y, Z = coord
                    cv2.putText(display,
                                f'X={X:+.0f} Y={Y:+.0f} Z={Z:.0f}mm',
                                (x1, max(y1 - 28, 28)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
                    print(f'[{cls_name}] ({cx_px},{cy_px}) '
                          f'X={X:+.1f} Y={Y:+.1f} Z={Z:.1f} mm  conf={conf:.2f}')
                else:
                    box_w, box_h = x2 - x1, y2 - y1
                    cv2.putText(display, f'no depth (box {box_w}x{box_h}px)',
                                (x1, max(y1 - 28, 28)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)

        # 状态栏
        depth_ok = self.depth is not None
        cv2.putText(display,
                    f'depth: {"OK" if depth_ok else "NO DATA"}  '
                    f'conf>={CONFIDENCE}  imgsz={IMGSZ}',
                    (10, display.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 255, 0) if depth_ok else (0, 0, 255), 1)

        cv2.imshow('Vision Test', display)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            rclpy.shutdown()
        elif key == ord('s'):
            fname = f'/tmp/capture_{int(self.get_clock().now().nanoseconds)}.jpg'
            cv2.imwrite(fname, display)
            print(f'[INFO] 截图保存: {fname}')


def main():
    rclpy.init()
    node = VisionTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
