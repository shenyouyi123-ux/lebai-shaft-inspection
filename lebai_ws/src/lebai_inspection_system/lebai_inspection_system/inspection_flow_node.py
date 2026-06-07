import json
import math
import os
import time
from enum import Enum, auto
from typing import Any, Dict, List, Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32MultiArray, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint


class FlowState(Enum):
    IDLE = auto()
    MOVING = auto()
    WAITING_DETECTION = auto()
    EXECUTING_ACTION = auto()
    COMPLETED = auto()


class InspectionFlowNode(Node):
    def __init__(self) -> None:
        super().__init__('inspection_flow')

        self.declare_parameter('points_file', '')
        self.declare_parameter('arm_controller_name', 'manipulator_controller')
        self.declare_parameter('gripper_controller_name', 'gripper_bridge_controller')
        self.declare_parameter('arm_action_name', '')
        self.declare_parameter('gripper_action_name', '')
        self.declare_parameter('arm_joint_names',
                               ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'])
        self.declare_parameter('max_joint_speed', 0.5)
        self.declare_parameter('min_move_duration_sec', 3.0)
        self.declare_parameter('detection_timeout_sec', 10.0)
        self.declare_parameter('aruco_trigger_id', 0)
        self.declare_parameter('pause_after_move_sec', 0.5)

        self.arm_controller = self.get_parameter('arm_controller_name').value
        self.gripper_controller = self.get_parameter('gripper_controller_name').value
        arm_action = self.get_parameter('arm_action_name').value
        gripper_action = self.get_parameter('gripper_action_name').value
        self.arm_joint_names = list(self.get_parameter('arm_joint_names').value)
        self.max_joint_speed = float(self.get_parameter('max_joint_speed').value)
        self.min_move_duration = float(self.get_parameter('min_move_duration_sec').value)
        self.detection_timeout = float(self.get_parameter('detection_timeout_sec').value)
        self.aruco_trigger_id = int(self.get_parameter('aruco_trigger_id').value)
        self.pause_after_move = float(self.get_parameter('pause_after_move_sec').value)

        points_file = self.get_parameter('points_file').value
        if not points_file:
            points_file = os.path.join(
                get_package_share_directory('lebai_inspection_system'),
                'config', 'inspection_flow_points.yaml')
        self.flow_config = self._load_config(points_file)
        self.waypoints: List[Dict[str, Any]] = self.flow_config.get('waypoints', [])
        self.home_joints: List[float] = self.flow_config.get('home_joints', [0.0] * 6)

        self._state = FlowState.IDLE
        self._wp_index = 0
        self._current_joints: Optional[List[float]] = None
        self._latest_detections: List[Dict] = []
        self._detection_wait_start: float = 0.0
        self._flow_active = False
        self._aruco_enabled = False  # ArUco 监听在到达初始位置后才启用

        arm_action_name = arm_action or f'/{self.arm_controller}/follow_joint_trajectory'
        gripper_action_name = gripper_action or f'/{self.gripper_controller}/follow_joint_trajectory'

        self.arm_action = ActionClient(self, FollowJointTrajectory, arm_action_name)
        self.gripper_action = ActionClient(self, FollowJointTrajectory, gripper_action_name)

        self.photo_client = self.create_client(Trigger, '/gauge_photo_trigger/trigger')
        self.temp_start_client = self.create_client(Trigger, '/temperature_inspection_logger/start_recording')
        self.temp_stop_client = self.create_client(Trigger, '/temperature_inspection_logger/stop_and_save')

        self.event_pub = self.create_publisher(String, '/inspection/events', 10)

        self.create_subscription(Int32MultiArray, '/aruco_detections', self._on_aruco, 10)
        self.create_subscription(String, '/yolo_detections', self._on_yolo_detections, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)

        self._tick_timer = self.create_timer(0.1, self._tick)
        self._startup_timer = self.create_timer(0.5, self._try_go_home)

        self.get_logger().info(
            f'巡检流程节点已启动，先移动到初始位置，然后等待 ArUco ID {self.aruco_trigger_id} 触发。'
            f' 共 {len(self.waypoints)} 个巡检点。'
        )

    def _load_config(self, path: str) -> Dict:
        if not os.path.exists(path):
            self.get_logger().error(f'配置文件不存在: {path}')
            return {'waypoints': [], 'home_joints': [0.0] * 6}
        with open(path, 'r', encoding='utf-8') as f:
            return yaml.safe_load(f) or {}

    def _try_go_home(self) -> None:
        if not self.arm_action.server_is_ready():
            self.get_logger().info('等待机械臂 action server...')
            return
        if self._current_joints is None:
            self.get_logger().info('等待 /joint_states...')
            return
        self._startup_timer.cancel()
        self.get_logger().info('移动到初始位置...')
        self._send_arm_goal(self.home_joints, 'go_home_startup')

    def _on_aruco(self, msg: Int32MultiArray) -> None:
        if not self._aruco_enabled:
            return
        if self._flow_active:
            return
        if self.aruco_trigger_id in msg.data:
            self.get_logger().info(f'检测到 ArUco ID {self.aruco_trigger_id}，启动巡检流程。')
            self._start_flow()

    def _on_yolo_detections(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self._latest_detections = data.get('detections', [])
        except (json.JSONDecodeError, KeyError):
            self._latest_detections = []

    def _on_joint_state(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        positions = [name_to_pos.get(n) for n in self.arm_joint_names]
        if any(p is None for p in positions):
            return
        self._current_joints = [float(p) for p in positions]

    def _start_flow(self) -> None:
        self._flow_active = True
        self._aruco_enabled = False
        self._wp_index = 0
        self._state = FlowState.MOVING
        self._publish_event('flow_started', {'total_waypoints': len(self.waypoints)})
        self._move_to_current_waypoint()

    def _tick(self) -> None:
        if self._state == FlowState.WAITING_DETECTION:
            self._check_detection()

    def _move_to_current_waypoint(self) -> None:
        if self._wp_index >= len(self.waypoints):
            self._complete_flow()
            return

        wp = self.waypoints[self._wp_index]
        name = wp.get('name', f'wp{self._wp_index}')
        joints = [float(v) for v in wp.get('joints', [])]

        if len(joints) != len(self.arm_joint_names):
            self.get_logger().error(f'巡检点 {name} 关节数不匹配，跳过。')
            self._wp_index += 1
            self._move_to_current_waypoint()
            return

        self.get_logger().info(f'移动到巡检点: {name} ({self._wp_index + 1}/{len(self.waypoints)})')
        self._publish_event('move_start', {'point': name, 'index': self._wp_index})
        self._state = FlowState.MOVING
        self._send_arm_goal(joints, name)

    def _send_arm_goal(self, target_joints: List[float], point_name: str) -> None:
        if not self.arm_action.server_is_ready():
            self.get_logger().warn('机械臂 action server 未就绪，等待...')
            self.arm_action.wait_for_server(timeout_sec=10.0)

        start = self._current_joints if self._current_joints else target_joints
        max_disp = max(abs(a - b) for a, b in zip(start, target_joints))
        duration = max(self.min_move_duration, max_disp / self.max_joint_speed)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.arm_joint_names
        goal.trajectory.points = [
            self._make_point(start, 0.0),
            self._make_point(target_joints, duration),
        ]

        future = self.arm_action.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_arm_goal_response(f, point_name))

    def _on_arm_goal_response(self, future, point_name: str) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'机械臂目标被拒绝: {point_name}')
            self._publish_event('move_rejected', {'point': point_name})
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: self._on_arm_result(f, point_name))

    def _on_arm_result(self, future, point_name: str) -> None:
        result = future.result().result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(f'移动失败: {point_name}, code={result.error_code}')
            self._publish_event('move_failed', {'point': point_name, 'code': int(result.error_code)})
            if point_name in ('home_init', 'go_home_startup'):
                self._flow_active = False
            return

        if point_name == 'go_home_startup':
            self.get_logger().info('已到达初始位置，开始监听 ArUco 触发。')
            self._aruco_enabled = True
            self._publish_event('home_reached', {'stage': 'startup'})
            return

        if point_name == 'home_init':
            self.get_logger().info('已到达初始位置，开始巡检。')
            self._publish_event('home_reached', {'stage': 'before_flow'})
            time.sleep(self.pause_after_move)
            self._move_to_current_waypoint()
            return

        self.get_logger().info(f'到达巡检点: {point_name}')
        self._publish_event('move_done', {'point': point_name})

        wp = self.waypoints[self._wp_index]
        wait_det = wp.get('wait_detection')

        if wait_det:
            self._state = FlowState.WAITING_DETECTION
            self._detection_wait_start = time.time()
            self.get_logger().info(
                f'等待检测: {wait_det["class"]} >= {wait_det["min_confidence"]}'
            )
        else:
            self._execute_waypoint_action()

    def _check_detection(self) -> None:
        wp = self.waypoints[self._wp_index]
        wait_det = wp.get('wait_detection', {})
        target_class = wait_det.get('class', '')
        min_conf = float(wait_det.get('min_confidence', 0.5))
        timeout = float(wait_det.get('timeout_sec', self.detection_timeout))

        for det in self._latest_detections:
            if det.get('class') == target_class and det.get('confidence', 0) >= min_conf:
                self.get_logger().info(
                    f'检测到 {target_class}，置信度 {det["confidence"]:.2f} >= {min_conf}'
                )
                self._publish_event('detection_ok', {
                    'class': target_class, 'confidence': det['confidence']
                })
                self._execute_waypoint_action()
                return

        if time.time() - self._detection_wait_start > timeout:
            self.get_logger().warn(f'检测超时 ({timeout}s)，继续执行。')
            self._publish_event('detection_timeout', {'class': target_class})
            self._execute_waypoint_action()

    def _execute_waypoint_action(self) -> None:
        self._state = FlowState.EXECUTING_ACTION
        wp = self.waypoints[self._wp_index]
        action = wp.get('action')
        gripper_rad = wp.get('gripper_rad')
        name = wp.get('name', f'wp{self._wp_index}')

        if action == 'photo_capture':
            self._do_photo_capture(name)
        elif action == 'open_gripper':
            self._do_gripper(1.0, name)
        elif action == 'close_gripper':
            self._do_gripper(0.0, name)
        elif action == 'temperature_record':
            pause_sec = wp.get('action_params', {}).get('pause_sec', 10.0)
            self._do_temperature_record(pause_sec, name)
        elif action == 'return_probe':
            self._do_return_probe(name)
        elif gripper_rad is not None:
            self._do_gripper(float(gripper_rad), name)
        else:
            self._advance_to_next()

    def _do_photo_capture(self, point_name: str) -> None:
        self.get_logger().info(f'{point_name}: 触发拍照...')
        if not self.photo_client.service_is_ready():
            self.get_logger().warn('拍照服务未就绪，跳过。')
            self._advance_to_next()
            return
        future = self.photo_client.call_async(Trigger.Request())
        future.add_done_callback(lambda f: self._on_photo_done(f, point_name))

    def _on_photo_done(self, future, point_name: str) -> None:
        try:
            result = future.result()
            self.get_logger().info(f'{point_name}: 拍照完成 - {result.message}')
            self._publish_event('photo_captured', {'point': point_name, 'path': result.message})
        except Exception as exc:
            self.get_logger().error(f'拍照失败: {exc}')
        self._advance_to_next()

    def _do_gripper(self, target_rad: float, point_name: str) -> None:
        action_name = '打开' if target_rad > 0.5 else '关闭'
        self.get_logger().info(f'{point_name}: {action_name}夹爪 -> {target_rad:.1f} rad')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['gripper_r_joint1']
        goal.trajectory.points = [self._make_point([target_rad], 1.0)]

        if not self.gripper_action.server_is_ready():
            self.get_logger().warn('夹爪 action server 未就绪。')
            self._advance_to_next()
            return

        future = self.gripper_action.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_gripper_response(f, point_name))

    def _on_gripper_response(self, future, point_name: str) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'夹爪目标被拒绝: {point_name}')
            self._advance_to_next()
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: self._on_gripper_result(f, point_name))

    def _on_gripper_result(self, future, point_name: str) -> None:
        result = future.result().result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(f'夹爪动作失败: {point_name}')
        else:
            self.get_logger().info(f'{point_name}: 夹爪动作完成')
        time.sleep(0.3)
        self._advance_to_next()

    def _do_temperature_record(self, pause_sec: float, point_name: str) -> None:
        self.get_logger().info(f'{point_name}: 开始温度记录，等待 {pause_sec}s...')
        if self.temp_start_client.service_is_ready():
            self.temp_start_client.call_async(Trigger.Request())
        self._publish_event('temperature_start', {'point': point_name, 'duration': pause_sec})

        def _finish_temp():
            time.sleep(pause_sec)
            if self.temp_stop_client.service_is_ready():
                future = self.temp_stop_client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
                try:
                    result = future.result()
                    self.get_logger().info(f'{point_name}: 温度记录完成 - {result.message}')
                except Exception:
                    pass
            self._publish_event('temperature_done', {'point': point_name})
            self._advance_to_next()

        import threading
        threading.Thread(target=_finish_temp, daemon=True).start()

    def _do_return_probe(self, point_name: str) -> None:
        self.get_logger().info(f'{point_name}: 放回传感器支架（开爪→等待→闭爪）')

        def _sequence():
            goal_open = FollowJointTrajectory.Goal()
            goal_open.trajectory.joint_names = ['gripper_r_joint1']
            goal_open.trajectory.points = [self._make_point([1.0], 1.0)]
            f = self.gripper_action.send_goal_async(goal_open)
            rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
            gh = f.result()
            if gh and gh.accepted:
                rf = gh.get_result_async()
                rclpy.spin_until_future_complete(self, rf, timeout_sec=5.0)

            time.sleep(1.0)

            goal_close = FollowJointTrajectory.Goal()
            goal_close.trajectory.joint_names = ['gripper_r_joint1']
            goal_close.trajectory.points = [self._make_point([0.0], 1.0)]
            f2 = self.gripper_action.send_goal_async(goal_close)
            rclpy.spin_until_future_complete(self, f2, timeout_sec=5.0)
            gh2 = f2.result()
            if gh2 and gh2.accepted:
                rf2 = gh2.get_result_async()
                rclpy.spin_until_future_complete(self, rf2, timeout_sec=5.0)

            self.get_logger().info(f'{point_name}: 传感器放回完成')
            self._advance_to_next()

        import threading
        threading.Thread(target=_sequence, daemon=True).start()

    def _advance_to_next(self) -> None:
        self._wp_index += 1
        if self._wp_index >= len(self.waypoints):
            self._complete_flow()
        else:
            time.sleep(self.pause_after_move)
            self._move_to_current_waypoint()

    def _complete_flow(self) -> None:
        self.get_logger().info('巡检流程完成，返回初始位置。')
        self._state = FlowState.COMPLETED
        self._publish_event('flow_completed', {'total_waypoints': len(self.waypoints)})
        self._send_arm_goal(self.home_joints, 'home')
        self._flow_active = False

    def _publish_event(self, event: str, payload: Dict) -> None:
        msg = String()
        msg.data = json.dumps({'event': event, **payload}, ensure_ascii=False)
        self.event_pub.publish(msg)

    @staticmethod
    def _make_point(positions: List[float], duration_sec: float) -> JointTrajectoryPoint:
        p = JointTrajectoryPoint()
        p.positions = positions
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        p.time_from_start = Duration(sec=sec, nanosec=nsec)
        return p


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InspectionFlowNode()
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
