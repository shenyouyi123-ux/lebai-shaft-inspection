import json
import os
import time
from collections import deque
from datetime import datetime
from typing import Deque, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger


class TemperatureInspectionLogger(Node):
    def __init__(self) -> None:
        super().__init__('temperature_inspection_logger')

        self.declare_parameter('output_directory', '~/inspection_data/logs')
        self.declare_parameter('output_filename', 'temperature_inspection.jsonl')
        self.declare_parameter('device_id', 'shaft_demo_001')
        self.declare_parameter('device_name', '轴系实验台')
        self.declare_parameter('point_name', 'left_bearing_top')
        self.declare_parameter('wait_duration_sec', 15.0)
        self.declare_parameter('stable_window_sec', 5.0)
        self.declare_parameter('sample_rate_hz', 1.0)
        self.declare_parameter('temperature_topic', '/probe_temperature')

        output_dir = self.get_parameter('output_directory').value
        self.output_directory = os.path.expanduser(output_dir)
        self.output_filename = self.get_parameter('output_filename').value
        self.device_id = self.get_parameter('device_id').value
        self.device_name = self.get_parameter('device_name').value
        self.point_name = self.get_parameter('point_name').value
        self.wait_duration_sec = float(self.get_parameter('wait_duration_sec').value)
        self.stable_window_sec = float(self.get_parameter('stable_window_sec').value)
        self.sample_rate_hz = float(self.get_parameter('sample_rate_hz').value)
        temperature_topic = self.get_parameter('temperature_topic').value

        os.makedirs(self.output_directory, exist_ok=True)

        self._temp_buffer: Deque[tuple] = deque(maxlen=1000)
        self._recording = False
        self._record_start_time: Optional[float] = None
        self._gauge_image_path: Optional[str] = None

        self.create_subscription(
            Float32,
            temperature_topic,
            self._on_temperature,
            10,
        )

        self.create_service(
            Trigger,
            '~/start_recording',
            self._on_start_recording,
        )

        self.create_service(
            Trigger,
            '~/stop_and_save',
            self._on_stop_and_save,
        )

        self.set_gauge_image_srv = self.create_service(
            Trigger,
            '~/set_gauge_image',
            self._on_set_gauge_image,
        )

        self.get_logger().info(
            f'温度记录节点已启动。'
            f' 等待时长={self.wait_duration_sec}s，'
            f'稳定窗口={self.stable_window_sec}s，'
            f'输出: {self.output_directory}/{self.output_filename}'
        )

    def _on_temperature(self, msg: Float32) -> None:
        now = time.time()
        self._temp_buffer.append((now, float(msg.data)))

    def _on_start_recording(self, _, response: Trigger.Response) -> Trigger.Response:
        if self._recording:
            response.success = False
            response.message = '已在记录中，请先调用 stop_and_save。'
            return response

        self._recording = True
        self._record_start_time = time.time()
        self._temp_buffer.clear()
        self.get_logger().info('开始温度记录...')
        response.success = True
        response.message = (
            f'开始记录，将持续 {self.wait_duration_sec}s，'
            f'取最后 {self.stable_window_sec}s 平均值。'
        )
        return response

    def _on_stop_and_save(self, _, response: Trigger.Response) -> Trigger.Response:
        if not self._recording:
            response.success = False
            response.message = '当前未在记录，请先调用 start_recording。'
            return response

        self._recording = False
        record = self._compute_and_save()
        response.success = True
        response.message = json.dumps(record, ensure_ascii=False)
        return response

    def _on_set_gauge_image(self, _, response: Trigger.Response) -> Trigger.Response:
        response.success = True
        response.message = '请在 request 中无需额外数据，此服务仅标记最近一次拍照路径。'
        return response

    def set_gauge_image_path(self, path: str) -> None:
        self._gauge_image_path = path

    def _compute_and_save(self) -> dict:
        now = time.time()
        all_samples = list(self._temp_buffer)

        total_samples = len(all_samples)
        temps_all = [t for _, t in all_samples]

        stable_cutoff = now - self.stable_window_sec
        stable_samples = [(ts, t) for ts, t in all_samples if ts >= stable_cutoff]
        stable_temps = [t for _, t in stable_samples]

        avg_temp = sum(stable_temps) / len(stable_temps) if stable_temps else 0.0

        elapsed = now - self._record_start_time if self._record_start_time else 0.0

        record = {
            'device_id': self.device_id,
            'device_name': self.device_name,
            'point': self.point_name,
            'timestamp': datetime.now().isoformat(),
            'gauge_image': self._gauge_image_path or '',
            'probe_temperature_avg': round(avg_temp, 2),
            'probe_temperature_unit': 'C',
            'sample_count': total_samples,
            'stable_window_sec': self.stable_window_sec,
            'stable_sample_count': len(stable_samples),
            'elapsed_sec': round(elapsed, 1),
            'temperature_series': [round(t, 2) for t in temps_all],
        }

        output_path = os.path.join(self.output_directory, self.output_filename)
        with open(output_path, 'a', encoding='utf-8') as f:
            f.write(json.dumps(record, ensure_ascii=False) + '\n')

        self.get_logger().info(
            f'巡检记录已保存: avg={avg_temp:.2f}°C, '
            f'samples={total_samples}, stable={len(stable_samples)}'
        )
        self._gauge_image_path = None
        return record


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TemperatureInspectionLogger()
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
