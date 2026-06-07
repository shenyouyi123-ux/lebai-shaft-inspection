import math
import random
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32, String


class TemperatureSerialNode(Node):
    def __init__(self) -> None:
        super().__init__('temperature_serial_node')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('simulate', False)
        self.declare_parameter('simulate_base_temp', 36.5)
        self.declare_parameter('simulate_noise', 0.3)
        self.declare_parameter('read_interval_sec', 1.0)

        self.serial_port = self.get_parameter('serial_port').value
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        self.simulate = bool(self.get_parameter('simulate').value)
        self.simulate_base_temp = float(self.get_parameter('simulate_base_temp').value)
        self.simulate_noise = float(self.get_parameter('simulate_noise').value)
        self.read_interval_sec = float(self.get_parameter('read_interval_sec').value)

        self.temp_pub = self.create_publisher(Float32, '/probe_temperature', 10)
        self.raw_pub = self.create_publisher(String, '/probe_temperature_raw', 10)

        self._serial = None
        self._running = True

        if self.simulate:
            self.get_logger().info(
                f'温度采集节点已启动，采集频率={1.0/self.read_interval_sec:.0f}Hz'
            )
            self._read_timer = self.create_timer(
                self.read_interval_sec, self._simulate_read
            )
        else:
            self._connect_serial()
            self._serial_thread = threading.Thread(
                target=self._serial_read_loop, daemon=True
            )
            self._serial_thread.start()

    def _connect_serial(self) -> None:
        try:
            import serial
            self._serial = serial.Serial(
                port=self.serial_port,
                baudrate=self.baud_rate,
                timeout=2.0,
            )
            self.get_logger().info(
                f'串口已连接: {self.serial_port} @ {self.baud_rate}'
            )
        except Exception as exc:
            self.get_logger().error(
                f'串口连接失败: {self.serial_port} - {exc}。'
                f'请检查设备连接或使用 simulate:=true 模拟模式。'
            )
            self._serial = None

    def _serial_read_loop(self) -> None:
        while self._running and rclpy.ok():
            if self._serial is None:
                time.sleep(2.0)
                self._connect_serial()
                continue

            try:
                line = self._serial.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    continue
                self._parse_and_publish(line)
            except Exception as exc:
                self.get_logger().warn(f'串口读取异常: {exc}')
                time.sleep(1.0)

    def _parse_and_publish(self, line: str) -> None:
        raw_msg = String()
        raw_msg.data = line
        self.raw_pub.publish(raw_msg)

        # 支持格式: "TEMP,36.52" 或 "TEMP,seq=12,ms=12000,value=36.52"
        try:
            if line.startswith('TEMP,'):
                parts = line[5:]
                if 'value=' in parts:
                    value_str = parts.split('value=')[1].split(',')[0]
                else:
                    value_str = parts.strip()
                temp = float(value_str)
                msg = Float32()
                msg.data = temp
                self.temp_pub.publish(msg)
        except (ValueError, IndexError) as exc:
            self.get_logger().debug(f'无法解析温度行: "{line}" - {exc}')

    def _simulate_read(self) -> None:
        noise = random.gauss(0, self.simulate_noise)
        temp = round(self.simulate_base_temp + noise, 1)

        line = f'TEMP,{temp:.1f}'
        self._parse_and_publish(line)

    def destroy_node(self) -> None:
        self._running = False
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TemperatureSerialNode()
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
