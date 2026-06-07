import os
from datetime import datetime
from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger


class GaugePhotoTrigger(Node):
    def __init__(self) -> None:
        super().__init__('gauge_photo_trigger')

        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('save_directory', '~/inspection_data/images')
        self.declare_parameter('device_id', 'shaft_demo_001')
        self.declare_parameter('image_format', 'png')

        self.image_topic = self.get_parameter('image_topic').value
        save_dir = self.get_parameter('save_directory').value
        self.save_directory = os.path.expanduser(save_dir)
        self.device_id = self.get_parameter('device_id').value
        self.image_format = self.get_parameter('image_format').value

        os.makedirs(self.save_directory, exist_ok=True)

        self._bridge = CvBridge()
        self._latest_image: Optional[np.ndarray] = None

        self.create_subscription(
            Image,
            self.image_topic,
            self._on_image,
            10,
        )

        self.create_service(
            Trigger,
            '~/trigger',
            self._on_trigger,
        )

        self.get_logger().info(
            f'拍照节点已启动，订阅 {self.image_topic}，'
            f'保存路径: {self.save_directory}，'
            f'触发服务: ~/trigger'
        )

    def _on_image(self, msg: Image) -> None:
        try:
            self._latest_image = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as exc:
            self.get_logger().warn(f'图像转换失败: {exc}')

    def _on_trigger(self, _, response: Trigger.Response) -> Trigger.Response:
        if self._latest_image is None:
            response.success = False
            response.message = (
                f'尚未收到图像数据，请确认 {self.image_topic} 正在发布。'
            )
            return response

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = f'{self.device_id}_{timestamp}.{self.image_format}'
        filepath = os.path.join(self.save_directory, filename)

        try:
            cv2.imwrite(filepath, self._latest_image)
        except Exception as exc:
            response.success = False
            response.message = f'图片保存失败: {exc}'
            return response

        response.success = True
        response.message = filepath
        self.get_logger().info(f'照片已保存: {filepath}')
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GaugePhotoTrigger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
