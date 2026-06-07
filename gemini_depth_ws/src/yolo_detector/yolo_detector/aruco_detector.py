#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Int32MultiArray


class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__('aruco_detector')

        self.declare_parameter('show_window', True)
        self.declare_parameter('marker_size_m', 0.05)

        self.show_window = bool(self.get_parameter('show_window').value)
        self.marker_size_m = float(self.get_parameter('marker_size_m').value)

        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.parameters)

        self.id_names = {
            0: 'Shaft System',
            3: 'Sensor Bracket',
        }

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(Image, '/camera/color/image_raw', self._rgb_cb, sensor_qos)
        self.detection_pub = self.create_publisher(Int32MultiArray, '/aruco_detections', 10)

        self.rgb = None
        self._capture_count = 0

        if self.show_window:
            cv2.namedWindow('ArUco Detector', cv2.WINDOW_NORMAL)
            cv2.resizeWindow('ArUco Detector', 960, 540)

        self.create_timer(1.0 / 30.0, self._display_loop)
        self.get_logger().info(
            f'ArUco 检测节点已启动: dict=DICT_4X4_50 '
            f'marker_size={self.marker_size_m:.3f}m show_window={self.show_window}'
        )

    def _rgb_cb(self, msg):
        try:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                self.rgb = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            else:
                self.rgb = img.copy()
        except Exception:
            pass

    def _display_loop(self):
        if self.rgb is None:
            return

        display = self.rgb.copy()
        corners, ids, _ = self.detector.detectMarkers(display)

        detected_ids = []
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(display, corners, ids)
            for i, marker_id in enumerate(ids.flatten()):
                detected_ids.append(int(marker_id))
                c = corners[i][0]
                cx = int(c[:, 0].mean())
                cy = int(c[:, 1].mean())
                name = self.id_names.get(int(marker_id), f'ID:{marker_id}')
                label = f'{name} (ID:{marker_id})'
                cv2.putText(
                    display, label,
                    (cx - 40, cy - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2,
                )

        msg = Int32MultiArray()
        msg.data = detected_ids
        self.detection_pub.publish(msg)

        count_text = f'ArUco: {len(detected_ids)} detected'
        cv2.putText(display, count_text, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        if detected_ids:
            ids_text = f'IDs: {detected_ids}'
            cv2.putText(display, ids_text, (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

        if self.show_window:
            cv2.imshow('ArUco Detector', display)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                rclpy.shutdown()
            elif key == ord('s'):
                self._capture_count += 1
                fname = f'/tmp/aruco_capture_{self._capture_count:03d}.jpg'
                cv2.imwrite(fname, display)
                self.get_logger().info(f'截图保存: {fname}')


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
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
