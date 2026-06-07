#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
import cv2
import numpy as np
import threading
import asyncio
import nest_asyncio
import time
import yaml

nest_asyncio.apply()

ROBOT_IP = "10.20.17.1"
DEFAULT_MODEL_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/gemini_depth_ws/'
    'runs_detect/inspection_3class/weights/best.pt'
)
DEFAULT_T_CAM2HAND_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/calibration/biaoding3/result.yaml'
)


class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__('yolo_detector')

        # 参数
        self.declare_parameter('model_path', DEFAULT_MODEL_PATH)
        self.declare_parameter('target_class', 'cube')
        self.declare_parameter('confidence', 0.5)
        self.declare_parameter('show_window', True)
        self.declare_parameter('imgsz', 1280)
        self.declare_parameter('enable_robot', False)
        self.declare_parameter('t_cam2hand_path', DEFAULT_T_CAM2HAND_PATH)

        self.model_path = self.get_parameter('model_path').value
        self.target_class = self.get_parameter('target_class').value
        self.conf_thresh = self.get_parameter('confidence').value
        self.show_window = self.get_parameter('show_window').value
        self.imgsz = int(self.get_parameter('imgsz').value)
        self.enable_robot = bool(self.get_parameter('enable_robot').value)
        self.t_cam2hand_path = self.get_parameter('t_cam2hand_path').value

        # 状态
        self.current_rgb = None
        self.current_depth = None
        self.intrinsics = None
        self.model = None
        self.lebai = None
        self.t_cam2hand = self._load_transform(self.t_cam2hand_path, 't_cam2hand_path')
        self._last_transform_warn_time = 0.0
        self._latest_boxes = []
        self._latest_qr = ('', None)
        self._infer_lock = threading.Lock()
        self._infer_running = False

        # QoS（匹配相机节点的 Best Effort）
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # 订阅
        self.create_subscription(Image, '/camera/color/image_raw', self.rgb_cb, sensor_qos)
        self.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', self.depth_cb, sensor_qos)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.info_cb, sensor_qos)

        # 发布
        self.target_pub = self.create_publisher(PointStamped, '/target_position', 10)
        self.qr_pub = self.create_publisher(String, '/qr_code_data', 10)
        self.relation_pub = self.create_publisher(String, '/target_end_relation', 10)
        self.last_relation_log_time = 0.0
        self.last_relation_status_time = 0.0

        # QR 解码器
        self.qr_detector = cv2.QRCodeDetector()

        if self.show_window:
            cv2.namedWindow('Vision Test', cv2.WINDOW_NORMAL)
            cv2.resizeWindow('Vision Test', 960, 540)

        # 后台加载模型；机械臂连接按需开启
        t = threading.Thread(target=self._init_components, daemon=True)
        t.start()

        # 显示定时器 30Hz，只负责画面渲染
        self.create_timer(1.0 / 30.0, self._display_loop)
        self.get_logger().info('YOLOv8 检测节点已启动')

    def _load_transform(self, path, param_name):
        if not path:
            self.get_logger().warn(f'{param_name} 为空，无法完成相机到末端坐标变换')
            return None
        try:
            if path.endswith(('.yaml', '.yml')):
                with open(path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f)
                matrix = np.array(data['matrix'], dtype=np.float64)
            else:
                matrix = np.load(path)
            if matrix.shape != (4, 4):
                raise ValueError(f'expected (4, 4), got {matrix.shape}')
            self.get_logger().info(f'加载手眼矩阵成功: {param_name} -> {path}')
            return matrix
        except Exception as exc:
            self.get_logger().error(f'加载手眼矩阵失败 {param_name}: {exc}')
            return None

    # ──────────────────────────────────────────────
    # 初始化
    # ──────────────────────────────────────────────
    def _init_components(self):
        # 加载 YOLOv8 模型
        try:
            from ultralytics import YOLO
            self.model = YOLO(self.model_path)
            dummy = np.zeros((480, 640, 3), dtype=np.uint8)
            self.model(dummy, imgsz=self.imgsz, conf=self.conf_thresh, verbose=False)
            names = self.model.names
            self.get_logger().info(f'YOLOv8 模型加载成功，类别: {names}')
        except Exception as e:
            self.get_logger().error(f'YOLOv8 模型加载失败: {e}')

        if not self.enable_robot:
            self.get_logger().info('机械臂连接已关闭，当前为纯视觉模式')
            return

        # 连接乐白机械臂
        try:
            import lebai_sdk
            lebai_sdk.init()

            async def connect():
                return await lebai_sdk.connect(ROBOT_IP, False)

            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            self.lebai = loop.run_until_complete(connect())
            loop.close()
            asyncio.set_event_loop(None)
            self.get_logger().info('乐白机械臂连接成功')
        except Exception as e:
            self.get_logger().warn(f'机械臂连接失败（仅视觉模式）: {e}')

    # ──────────────────────────────────────────────
    # 回调
    # ──────────────────────────────────────────────
    def rgb_cb(self, msg):
        self.current_rgb = self._decode_image(msg)
        self._trigger_infer()

    def depth_cb(self, msg):
        self.current_depth = self._decode_depth(msg)

    def info_cb(self, msg):
        if self.intrinsics is None:
            self.intrinsics = {
                'fx': msg.k[0], 'fy': msg.k[4],
                'cx': msg.k[2], 'cy': msg.k[5]
            }
            self.get_logger().info(
                f'相机内参: fx={msg.k[0]:.1f} fy={msg.k[4]:.1f} '
                f'cx={msg.k[2]:.1f} cy={msg.k[5]:.1f}'
            )

    # ──────────────────────────────────────────────
    # 图像解码
    # ──────────────────────────────────────────────
    def _decode_image(self, msg):
        try:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img
        except Exception:
            return None

    def _decode_depth(self, msg):
        try:
            depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            return depth.astype(np.float32)
        except Exception:
            return None

    def _trigger_infer(self):
        if self.model is None or self.current_rgb is None:
            return
        with self._infer_lock:
            if self._infer_running:
                return
            self._infer_running = True
        frame = self.current_rgb.copy()
        depth = None if self.current_depth is None else self.current_depth.copy()
        threading.Thread(target=self._run_infer, args=(frame, depth), daemon=True).start()

    # ──────────────────────────────────────────────
    # 坐标转换
    # ──────────────────────────────────────────────
    def _get_depth_mm_box(self, depth_image, rgb_shape, x1, y1, x2, y2):
        """用检测框内区域深度中值替代中心点深度，提升稳定性。"""
        if depth_image is None:
            return None
        dh, dw = depth_image.shape
        rgb_h, rgb_w = rgb_shape[:2]

        mx1 = int((x1 * 0.15 + x2 * 0.85) * dw / rgb_w)
        mx2 = int((x1 * 0.85 + x2 * 0.15) * dw / rgb_w)
        my1 = int((y1 * 0.15 + y2 * 0.85) * dh / rgb_h)
        my2 = int((y1 * 0.85 + y2 * 0.15) * dh / rgb_h)
        mx1, mx2 = sorted([max(0, mx1), min(dw - 1, mx2)])
        my1, my2 = sorted([max(0, my1), min(dh - 1, my2)])

        if mx2 - mx1 < 2 or my2 - my1 < 2:
            mx1 = max(0, int(x1 * dw / rgb_w))
            mx2 = min(dw - 1, int(x2 * dw / rgb_w))
            my1 = max(0, int(y1 * dh / rgb_h))
            my2 = min(dh - 1, int(y2 * dh / rgb_h))

        if mx2 <= mx1 or my2 <= my1:
            return None

        region = depth_image[my1:my2 + 1, mx1:mx2 + 1]
        valid = region[(region > 200) & (region < 4000)]
        if len(valid) == 0:
            return None
        return float(np.median(valid))

    def _pixel_to_camera(self, u, v, depth_mm):
        """像素 + 深度 → 相机坐标系 (mm)"""
        if self.intrinsics is None or depth_mm is None:
            return None
        fx, fy = self.intrinsics['fx'], self.intrinsics['fy']
        cx, cy = self.intrinsics['cx'], self.intrinsics['cy']
        x = (u - cx) * depth_mm / fx
        y = (v - cy) * depth_mm / fy
        return np.array([x, y, depth_mm])

    def _camera_to_end(self, p_cam):
        """相机坐标系 → 末端坐标系 (mm)"""
        if self.t_cam2hand is None:
            now = time.monotonic()
            if now - self._last_transform_warn_time > 1.0:
                self.get_logger().warn('手眼矩阵未加载，跳过目标坐标发布')
                self._last_transform_warn_time = now
            return None
        h = np.append(p_cam, 1.0)
        return (self.t_cam2hand @ h)[:3]

    def _get_end_to_base(self):
        """从乐白 SDK 获取末端相对基座的齐次矩阵"""
        if not self.enable_robot or self.lebai is None:
            return np.eye(4)
        try:
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            tcp = loop.run_until_complete(self.lebai.get_tcp())
            loop.close()
            asyncio.set_event_loop(None)
            x, y, z = tcp['x'] * 1000, tcp['y'] * 1000, tcp['z'] * 1000
            rx, ry, rz = tcp['rx'], tcp['ry'], tcp['rz']

            Rx = np.array([[1, 0, 0],
                           [0, np.cos(rx), -np.sin(rx)],
                           [0, np.sin(rx),  np.cos(rx)]])
            Ry = np.array([[ np.cos(ry), 0, np.sin(ry)],
                           [0, 1, 0],
                           [-np.sin(ry), 0, np.cos(ry)]])
            Rz = np.array([[np.cos(rz), -np.sin(rz), 0],
                           [np.sin(rz),  np.cos(rz), 0],
                           [0, 0, 1]])
            R = Rz @ Ry @ Rx
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = [x, y, z]
            return T
        except Exception as e:
            self.get_logger().warn(f'获取末端位姿失败: {e}')
            return np.eye(4)

    def _end_to_base(self, p_end, T):
        h = np.append(p_end, 1.0)
        return (T @ h)[:3]

    # ──────────────────────────────────────────────
    # 发布目标坐标
    # ──────────────────────────────────────────────
    def _publish_target(self, p_base):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.point.x = float(p_base[0])
        msg.point.y = float(p_base[1])
        msg.point.z = float(p_base[2])
        self.target_pub.publish(msg)
        self.get_logger().info(
            f'目标基座坐标: X={p_base[0]:.1f} Y={p_base[1]:.1f} Z={p_base[2]:.1f} mm'
        )

    def _publish_target_end_relation(self, p_target_base, p_end_base):
        delta = p_target_base - p_end_base
        dist = np.linalg.norm(delta)
        text = (
            f'Target-End(mm): '
            f'dX={delta[0]:+.1f}, dY={delta[1]:+.1f}, dZ={delta[2]:+.1f}, D={dist:.1f}'
        )
        self.relation_pub.publish(String(data=text))

        now = time.monotonic()
        if now - self.last_relation_log_time > 0.5:
            self.get_logger().info(text)
            self.last_relation_log_time = now

    def _publish_relation_status(self, status_text):
        now = time.monotonic()
        if now - self.last_relation_status_time > 1.0:
            self.relation_pub.publish(String(data=f'STATUS: {status_text}'))
            self.last_relation_status_time = now

    def _run_infer(self, frame, depth_image):
        try:
            qr_data = ''
            qr_bbox = None
            try:
                qr_data, bbox, _ = self.qr_detector.detectAndDecode(frame)
            except cv2.error:
                bbox = None
            if qr_data:
                self.qr_pub.publish(String(data=qr_data))
                self.get_logger().info(f'二维码: {qr_data}')
                if bbox is not None:
                    qr_bbox = bbox.astype(int).reshape(-1, 2)
            self._latest_qr = (qr_data, qr_bbox)

            if self.model is None:
                self._publish_relation_status('waiting for YOLO model load')
                self._latest_boxes = []
                return

            results = self.model(frame, imgsz=self.imgsz, conf=self.conf_thresh, verbose=False)
            T_end2base = self._get_end_to_base()
            p_end_base = T_end2base[:3, 3]
            boxes = []
            target_found = False
            relation_published = False

            for box in results[0].boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                conf = float(box.conf[0])
                cls_id = int(box.cls[0])
                cls_name = self.model.names[cls_id]
                cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                is_target = (cls_name == self.target_class)

                p_cam = None
                p_base = None
                delta = None
                depth_mm = self._get_depth_mm_box(depth_image, frame.shape, x1, y1, x2, y2)
                if depth_mm is not None:
                    p_cam = self._pixel_to_camera(cx, cy, depth_mm)

                if is_target:
                    target_found = True
                    if p_cam is not None:
                        p_end = self._camera_to_end(p_cam)
                        if p_end is not None:
                            p_base = self._end_to_base(p_end, T_end2base)
                            delta = p_base - p_end_base
                            self._publish_target(p_base)
                            self._publish_target_end_relation(p_base, p_end_base)
                            relation_published = True

                boxes.append({
                    'x1': x1,
                    'y1': y1,
                    'x2': x2,
                    'y2': y2,
                    'conf': conf,
                    'cls_name': cls_name,
                    'cx': cx,
                    'cy': cy,
                    'is_target': is_target,
                    'p_cam': p_cam,
                    'p_base': p_base,
                    'delta': delta,
                })

            self._latest_boxes = boxes

            if not target_found:
                self._publish_relation_status(f'target class {self.target_class} not detected')
            elif not relation_published:
                self._publish_relation_status('target detected but depth invalid/unavailable')
        finally:
            with self._infer_lock:
                self._infer_running = False

    # ──────────────────────────────────────────────
    # 画面渲染
    # ──────────────────────────────────────────────
    def _display_loop(self):
        if self.current_rgb is None:
            return

        display = self.current_rgb.copy()

        qr_data, qr_bbox = self._latest_qr
        if qr_data:
            if qr_bbox is not None:
                cv2.polylines(display, [qr_bbox], True, (0, 255, 255), 2)
                cv2.putText(display, f'QR: {qr_data}', tuple(qr_bbox[0]),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        if self.model is None:
            cv2.putText(display, 'Loading YOLO model...', (20, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        else:
            for box in self._latest_boxes:
                x1, y1, x2, y2 = box['x1'], box['y1'], box['x2'], box['y2']
                conf = box['conf']
                cls_name = box['cls_name']
                cx, cy = box['cx'], box['cy']
                is_target = box['is_target']
                p_cam = box['p_cam']
                p_base = box['p_base']
                delta = box['delta']
                color = (255, 0, 255) if is_target else (0, 255, 0)

                cv2.rectangle(display, (x1, y1), (x2, y2), color, 2)
                cv2.circle(display, (cx, cy), 4, color, -1)
                cv2.putText(display, f'{cls_name} {conf:.2f}',
                            (x1, max(y1 - 8, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

                if p_cam is not None:
                    cv2.putText(display,
                                f'X={p_cam[0]:+.0f} Y={p_cam[1]:+.0f} Z={p_cam[2]:.0f}mm',
                                (x1, max(y1 - 28, 28)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
                else:
                    box_w, box_h = x2 - x1, y2 - y1
                    cv2.putText(display, f'no depth (box {box_w}x{box_h}px)',
                                (x1, max(y1 - 28, 28)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)

                if is_target and p_base is not None:
                    cv2.putText(display,
                                f'Base: X={p_base[0]:+.0f} Y={p_base[1]:+.0f} Z={p_base[2]:+.0f}mm',
                                (x1, max(y1 - 48, 48)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
                    if delta is not None:
                        dist = np.linalg.norm(delta)
                        cv2.putText(display,
                                    f'dE: dX={delta[0]:+.0f} dY={delta[1]:+.0f} dZ={delta[2]:+.0f} D={dist:.0f}mm',
                                    (x1, max(y1 - 68, 68)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

        if self.current_depth is None:
            self._publish_relation_status('waiting for depth image')

        if self.show_window:
            depth_ok = self.current_depth is not None
            cv2.putText(display,
                        f'depth: {"OK" if depth_ok else "NO DATA"}  '
                        f'conf>={self.conf_thresh:.2f}  imgsz={self.imgsz}  '
                        f'target={self.target_class}  robot={"ON" if self.enable_robot else "OFF"}',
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
                self.get_logger().info(f'截图保存: {fname}')


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorNode()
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
