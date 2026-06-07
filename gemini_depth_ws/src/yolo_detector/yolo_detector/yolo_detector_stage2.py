#!/usr/bin/env python3
import asyncio
import json
import os
import threading

import cv2
import nest_asyncio
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

nest_asyncio.apply()

DEFAULT_MODEL_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/gemini_depth_ws/'
    'runs_detect/inspection_3class/weights/best.pt'
)
DEFAULT_T_CAM2HAND_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/calibration/biaoding3/result.yaml'
)
DEFAULT_ROBOT_IP = '10.20.17.1'


class YoloDetectorStage2Node(Node):
    def __init__(self):
        super().__init__('yolo_detector_stage2')

        self.declare_parameter('model_path', DEFAULT_MODEL_PATH)
        self.declare_parameter('target_class', 'cube')
        self.declare_parameter('confidence', 0.15)
        self.declare_parameter('imgsz', 1280)
        self.declare_parameter('show_window', True)
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('aligned_depth_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('depth_min_mm', 200.0)
        self.declare_parameter('depth_max_mm', 4000.0)
        self.declare_parameter('static_base_transform_path', '')
        self.declare_parameter('enable_robot', True)
        self.declare_parameter('robot_ip', DEFAULT_ROBOT_IP)
        self.declare_parameter('t_cam2hand_path', DEFAULT_T_CAM2HAND_PATH)

        self.model_path = self.get_parameter('model_path').value
        self.target_class = self.get_parameter('target_class').value
        self.conf_thresh = float(self.get_parameter('confidence').value)
        self.imgsz = int(self.get_parameter('imgsz').value)
        self.show_window = bool(self.get_parameter('show_window').value)
        self.depth_topic = self.get_parameter('depth_topic').value
        self.aligned_depth_topic = self.get_parameter('aligned_depth_topic').value
        self.depth_min_mm = float(self.get_parameter('depth_min_mm').value)
        self.depth_max_mm = float(self.get_parameter('depth_max_mm').value)
        self.static_base_transform_path = self.get_parameter('static_base_transform_path').value
        self.enable_robot = bool(self.get_parameter('enable_robot').value)
        self.robot_ip = self.get_parameter('robot_ip').value
        self.t_cam2hand_path = self.get_parameter('t_cam2hand_path').value

        self.rgb = None
        self.depth = None
        self.intrinsics = None
        self.model = None
        self.model_error = None
        self.lebai = None
        self.robot_error = None
        self._robot_loop = None
        self._tcp_cache = None
        self._tcp_lock = threading.Lock()
        self.depth_source = 'none'
        self._latest_boxes = []
        self._infer_lock = threading.Lock()
        self._infer_running = False
        self._static_cam2base = self._load_transform(self.static_base_transform_path, 'static_base_transform_path')
        self._cam2hand = self._load_transform(self.t_cam2hand_path, 't_cam2hand_path')

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(Image, '/camera/color/image_raw', self._rgb_cb, sensor_qos)
        self.create_subscription(
            Image,
            self.depth_topic,
            lambda msg: self._depth_cb(msg, self.depth_topic),
            sensor_qos,
        )
        if self.aligned_depth_topic and self.aligned_depth_topic != self.depth_topic:
            self.create_subscription(
                Image,
                self.aligned_depth_topic,
                lambda msg: self._depth_cb(msg, self.aligned_depth_topic),
                sensor_qos,
            )
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self._info_cb, sensor_qos)
        self.target_pub = self.create_publisher(PointStamped, '/target_position', 10)
        self.detections_pub = self.create_publisher(String, '/yolo_detections', 10)

        if self.show_window:
            cv2.namedWindow('YOLO Stage2', cv2.WINDOW_NORMAL)
            cv2.resizeWindow('YOLO Stage2', 960, 540)

        threading.Thread(target=self._init_components, daemon=True).start()
        self.create_timer(1.0 / 30.0, self._display_loop)

        self.get_logger().info('Stage2 节点已启动：cube 检测 + 深度测距 + 坐标显示')
        self.get_logger().info(
            f'target_class={self.target_class} conf={self.conf_thresh:.2f} imgsz={self.imgsz} '
            f'depth_topic={self.depth_topic} aligned_depth_topic={self.aligned_depth_topic}'
        )

    def _load_transform(self, path, param_name):
        if not path:
            return None
        try:
            if path.endswith(('.yaml', '.yml')):
                with open(path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f)
                matrix = np.array(data['matrix'], dtype=np.float64)
            else:
                matrix = np.load(path)
            if matrix.shape != (4, 4):
                raise ValueError(f'expected shape (4, 4), got {matrix.shape}')
            self.get_logger().info(f'加载变换矩阵成功: {param_name} -> {path}')
            return matrix.astype(np.float64)
        except Exception as exc:
            self.get_logger().warn(f'加载变换矩阵失败 {param_name}: {exc}')
            return None

    def _init_components(self):
        try:
            from ultralytics import YOLO

            self.model = YOLO(self.model_path)
            dummy = np.zeros((480, 640, 3), dtype=np.uint8)
            self.model(dummy, imgsz=self.imgsz, conf=self.conf_thresh, verbose=False)
            self.get_logger().info(f'模型加载成功，类别: {self.model.names}')
        except Exception as exc:
            self.model_error = str(exc)
            self.get_logger().error(f'模型加载失败: {exc}')

        if not self.enable_robot:
            return

        if self._cam2hand is None:
            self.robot_error = 't_cam2hand not loaded'
            self.get_logger().warn('机械臂基座坐标链路未启用：未加载 t_cam2hand 变换矩阵')
            return

        try:
            import lebai_sdk

            lebai_sdk.init()
            self._robot_loop = asyncio.new_event_loop()

            def _run_loop(loop):
                asyncio.set_event_loop(loop)
                loop.run_forever()

            threading.Thread(target=_run_loop, args=(self._robot_loop,), daemon=True).start()
            future = asyncio.run_coroutine_threadsafe(self._connect_robot_and_poll(), self._robot_loop)
            future.result(timeout=10)
        except Exception as exc:
            self.robot_error = str(exc)
            self.get_logger().warn(f'机械臂连接失败: {exc}')

    async def _connect_robot_and_poll(self):
        import lebai_sdk

        self.lebai = await lebai_sdk.connect(self.robot_ip, False)
        self.robot_error = None
        self.get_logger().info('机械臂连接成功')
        asyncio.create_task(self._poll_tcp_pose())

    async def _poll_tcp_pose(self):
        while True:
            try:
                kin = await self.lebai.get_kin_data()
                with self._tcp_lock:
                    self._tcp_cache = kin['actual_tcp_pose']
                self.robot_error = None
            except Exception as exc:
                self.robot_error = str(exc)
            await asyncio.sleep(0.05)

    def _rgb_cb(self, msg):
        frame = self._decode_image(msg)
        if frame is None:
            return
        self.rgb = frame
        self._trigger_infer()

    def _depth_cb(self, msg, source_name):
        try:
            depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            self.depth = depth.astype(np.float32)
            self.depth_source = source_name
        except Exception:
            self.depth = None
            self.depth_source = 'decode_error'

    def _info_cb(self, msg):
        if self.intrinsics is None:
            self.intrinsics = {
                'fx': msg.k[0],
                'fy': msg.k[4],
                'cx': msg.k[2],
                'cy': msg.k[5],
            }
            self.get_logger().info(
                f'相机内参已接收: fx={msg.k[0]:.2f} fy={msg.k[4]:.2f} '
                f'cx={msg.k[2]:.2f} cy={msg.k[5]:.2f}'
            )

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
        depth = None if self.depth is None else self.depth.copy()
        threading.Thread(target=self._run_infer, args=(frame, depth), daemon=True).start()

    def _get_depth_mm_box(self, depth_image, rgb_shape, x1, y1, x2, y2):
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
        valid = region[(region > self.depth_min_mm) & (region < self.depth_max_mm)]
        if len(valid) == 0:
            return None
        return float(np.median(valid))

    def _pixel_to_camera(self, u, v, depth_mm):
        if self.intrinsics is None or depth_mm is None:
            return None
        fx, fy = self.intrinsics['fx'], self.intrinsics['fy']
        cx, cy = self.intrinsics['cx'], self.intrinsics['cy']
        x = (u - cx) * depth_mm / fx
        y = (v - cy) * depth_mm / fy
        return np.array([x, y, depth_mm], dtype=np.float64)

    def _apply_transform(self, point, transform):
        if point is None or transform is None:
            return None
        homo = np.append(point, 1.0)
        return (transform @ homo)[:3]

    def _get_end_to_base_transform(self):
        if not self.enable_robot or self.lebai is None:
            return None
        with self._tcp_lock:
            tcp = None if self._tcp_cache is None else dict(self._tcp_cache)
        if tcp is None:
            return None

        x, y, z = tcp['x'] * 1000.0, tcp['y'] * 1000.0, tcp['z'] * 1000.0
        rx, ry, rz = tcp['rx'], tcp['ry'], tcp['rz']

        rx_mat = np.array([
            [1.0, 0.0, 0.0],
            [0.0, np.cos(rx), -np.sin(rx)],
            [0.0, np.sin(rx), np.cos(rx)],
        ])
        ry_mat = np.array([
            [np.cos(ry), 0.0, np.sin(ry)],
            [0.0, 1.0, 0.0],
            [-np.sin(ry), 0.0, np.cos(ry)],
        ])
        rz_mat = np.array([
            [np.cos(rz), -np.sin(rz), 0.0],
            [np.sin(rz), np.cos(rz), 0.0],
            [0.0, 0.0, 1.0],
        ])
        transform = np.eye(4, dtype=np.float64)
        transform[:3, :3] = rz_mat @ ry_mat @ rx_mat
        transform[:3, 3] = [x, y, z]
        return transform

    def _publish_target(self, p_base):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.point.x = float(p_base[0])
        msg.point.y = float(p_base[1])
        msg.point.z = float(p_base[2])
        self.target_pub.publish(msg)

    def _camera_to_base(self, p_cam):
        if p_cam is None:
            return None
        if self._static_cam2base is not None:
            return self._apply_transform(p_cam, self._static_cam2base)
        if self.enable_robot and self._cam2hand is not None:
            p_end = self._apply_transform(p_cam, self._cam2hand)
            t_end2base = self._get_end_to_base_transform()
            if t_end2base is None:
                return None
            return self._apply_transform(p_end, t_end2base)
        return None

    def _run_infer(self, frame, depth_image):
        try:
            results = self.model(frame, imgsz=self.imgsz, conf=self.conf_thresh, verbose=False)
            all_detections = []
            boxes = []
            for box in results[0].boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                conf = float(box.conf[0])
                cls_name = self.model.names[int(box.cls[0])]

                all_detections.append({'class': cls_name, 'confidence': round(conf, 3),
                                       'bbox': [x1, y1, x2, y2]})

                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2
                depth_mm = self._get_depth_mm_box(depth_image, frame.shape, x1, y1, x2, y2)
                p_cam = self._pixel_to_camera(cx, cy, depth_mm)
                p_base = self._camera_to_base(p_cam)

                if cls_name == self.target_class and p_base is not None:
                    self._publish_target(p_base)

                boxes.append({
                    'x1': x1,
                    'y1': y1,
                    'x2': x2,
                    'y2': y2,
                    'conf': conf,
                    'cls_name': cls_name,
                    'cx': cx,
                    'cy': cy,
                    'depth_mm': depth_mm,
                    'p_cam': p_cam,
                    'p_base': p_base,
                })
            self._latest_boxes = boxes
            det_msg = String()
            det_msg.data = json.dumps({'detections': all_detections})
            self.detections_pub.publish(det_msg)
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
        else:
            for box in self._latest_boxes:
                x1, y1, x2, y2 = box['x1'], box['y1'], box['x2'], box['y2']
                conf = box['conf']
                cls_name = box['cls_name']
                cx, cy = box['cx'], box['cy']
                depth_mm = box['depth_mm']
                p_cam = box['p_cam']
                p_base = box['p_base']

                cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.circle(display, (cx, cy), 4, (0, 255, 0), -1)
                cv2.putText(display, f'{cls_name} {conf:.2f}',
                            (x1, max(y1 - 8, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                if p_cam is not None:
                    cam_text = (
                        f'Cam: X={p_cam[0]:+.0f} Y={p_cam[1]:+.0f} '
                        f'Z={p_cam[2]:.0f}mm'
                    )
                    cv2.putText(display, cam_text,
                                (x1, max(y1 - 28, 28)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 200, 255), 2)
                elif depth_mm is None:
                    cv2.putText(display, 'Cam: no depth',
                                (x1, max(y1 - 28, 28)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

                if p_base is not None:
                    base_text = (
                        f'Base: X={p_base[0]:+.0f} Y={p_base[1]:+.0f} '
                        f'Z={p_base[2]:+.0f}mm'
                    )
                    cv2.putText(display, base_text,
                                (x1, min(y2 + 20, display.shape[0] - 10)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
                else:
                    cv2.putText(display, 'Base: unavailable',
                                (x1, min(y2 + 20, display.shape[0] - 10)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

        depth_status = self.depth_source if self.depth is not None else 'NO DATA'
        intrinsics_status = 'OK' if self.intrinsics is not None else 'NO INFO'
        base_status = 'OK'
        if self._static_cam2base is not None:
            base_status = 'STATIC TF'
        elif self.enable_robot and self.lebai is not None and self._cam2hand is not None and self._tcp_cache is not None:
            base_status = 'ROBOT TF'
        elif self.enable_robot:
            base_status = 'WAIT ROBOT'
        else:
            base_status = 'OFF'

        if self.enable_robot and self.robot_error:
            base_status = 'ROBOT ERR'

        status = (
            f'model: {"ready" if self.model is not None else "loading"}  '
            f'depth: {depth_status}  info: {intrinsics_status}  '
            f'base: {base_status}  conf>={self.conf_thresh:.2f}  imgsz={self.imgsz}'
        )
        cv2.putText(display, status, (10, display.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        if self.show_window:
            cv2.imshow('YOLO Stage2', display)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                rclpy.shutdown()
            elif key == ord('s'):
                fname = f'/tmp/capture_{int(self.get_clock().now().nanoseconds)}.jpg'
                cv2.imwrite(fname, display)
                self.get_logger().info(f'截图保存: {fname}')

    def destroy_node(self):
        if self._robot_loop is not None:
            try:
                self._robot_loop.call_soon_threadsafe(self._robot_loop.stop)
            except Exception:
                pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorStage2Node()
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
