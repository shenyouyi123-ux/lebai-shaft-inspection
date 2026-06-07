#!/usr/bin/env python3
"""
grasp_executor.py

基于 /target_position 执行手动抓取（纯 lebai SDK，无 MoveIt 依赖）。

设计原则：
1. 视觉节点只负责给出稳定的 base_link 坐标。
2. 执行器只在目标“新鲜且稳定”时允许抓取。
3. 抓取姿态沿用当前末端姿态，不额外跟随相机旋转。
4. 相机即便安装方向接近反装，只要手眼标定基于当前真实安装状态完成，
   抓取执行阶段都不需要再手工做坐标翻转补偿。
"""

import argparse
import asyncio
import math
import threading
import time
from collections import deque

import lebai_sdk
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from visualization_msgs.msg import Marker

ROBOT_IP = "10.20.17.1"

# 抓取参数（单位：m）
APPROACH_HEIGHT = 0.10
LIFT_HEIGHT = 0.120
DEFAULT_GRASP_BIAS_X = -0.090
DEFAULT_GRASP_BIAS_Y = 0.060
DEFAULT_GRASP_BIAS_Z = 0.130
MOVEL_SPEED = 0.04
MOVEL_ACC = 0.10
MOVEJ_SPEED = 1.20
MOVEJ_ACC = 1.20

# 夹爪参数
CLAW_OPEN_FORCE = 100
CLAW_OPEN_AMP = 100
CLAW_CLOSE_FORCE = 60
CLAW_CLOSE_AMP = 0

# 目标稳定性判据
TARGET_TIMEOUT_SEC = 0.40
STABILITY_WINDOW_SEC = 0.80
MIN_TARGET_SAMPLES = 4
MAX_STD_XY_MM = 4.0
MAX_STD_Z_MM = 6.0

# 工作空间限制（base_link，单位：m）
WORKSPACE_X = (-0.60, 1.20)
WORKSPACE_Y = (-2.00, 1.20)
WORKSPACE_Z = (0.00, 1.00)  # Z 轴向上为正，下限 250mm 防打桌面

# home 关节角度（如与你的机械臂实际零位不符，可按需修改）
HOME_JOINTS = {'j1': 0.0, 'j2': 0.0, 'j3': 0.0, 'j4': 0.0, 'j5': 0.0, 'j6': 0.0}

# 固定抓取姿态（rx/ry/rz，单位：rad）
# 用示教器把机械臂摆到目标抓取角度，执行 status 或 print_status 读出当前 rx/ry/rz 填入
# 设为 None 则沿用当前末端姿态（旧行为）
GRASP_FIXED_RX = 2.531  # 145 deg，斜向下 45°
GRASP_FIXED_RY = 0.000  # 0 deg
GRASP_FIXED_RZ = None   # 沿用当前末端 rz


class GraspExecutor(Node):
    def __init__(self, bias_x, bias_y, bias_z):
        super().__init__('grasp_executor')

        self._busy = False
        self._target_history = deque(maxlen=120)
        self._target_lock = threading.Lock()
        self.bias_x = bias_x
        self.bias_y = bias_y
        self.bias_z = bias_z

        self._loop = asyncio.new_event_loop()

        def _run_loop(loop):
            asyncio.set_event_loop(loop)
            loop.run_forever()

        threading.Thread(target=_run_loop, args=(self._loop,), daemon=True).start()

        self.create_subscription(PointStamped, '/target_position', self._target_cb, 10)
        self._marker_pub = self.create_publisher(Marker, '/grasp_marker', 10)

        self._robot = None
        asyncio.run_coroutine_threadsafe(self._connect_robot(), self._loop)
        self.get_logger().info(
            f'抓取偏置: bx={self.bias_x*1000:.1f}mm '
            f'by={self.bias_y*1000:.1f}mm bz={self.bias_z*1000:.1f}mm'
        )

    async def _connect_robot(self):
        try:
            lebai_sdk.init()
            self._robot = await lebai_sdk.connect(ROBOT_IP, False)
            self.get_logger().info('乐白机械臂连接成功')
            try:
                await self._robot.start_sys()
                self.get_logger().info('机器人已执行 start_sys')
            except Exception as exc:
                self.get_logger().warn(f'start_sys 调用失败或已处于可运动状态: {exc}')
        except Exception as exc:
            self.get_logger().error(f'机械臂连接失败: {exc}')

    def _target_cb(self, msg: PointStamped):
        now = time.monotonic()
        sample = (
            now,
            msg.point.x / 1000.0,
            msg.point.y / 1000.0,
            msg.point.z / 1000.0,
        )
        with self._target_lock:
            self._target_history.append(sample)
        self._publish_marker(sample[1], sample[2], sample[3])

    def _publish_marker(self, x, y, z):
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = 'base_link'
        marker.ns = 'grasp_target'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.04
        marker.color.r = 1.0
        marker.color.g = 0.3
        marker.color.b = 0.0
        marker.color.a = 0.9
        marker.lifetime.sec = 2
        self._marker_pub.publish(marker)

        arrow = Marker()
        arrow.header = marker.header
        arrow.ns = 'grasp_target'
        arrow.id = 1
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose.position.x = x
        arrow.pose.position.y = y
        arrow.pose.position.z = z + APPROACH_HEIGHT
        arrow.pose.orientation.w = 1.0
        arrow.scale.x = 0.02
        arrow.scale.y = 0.04
        arrow.scale.z = APPROACH_HEIGHT
        arrow.color.r = 0.0
        arrow.color.g = 0.5
        arrow.color.b = 1.0
        arrow.color.a = 0.8
        arrow.lifetime.sec = 2
        self._marker_pub.publish(arrow)

    def _run_async(self, coro, timeout=15.0):
        future = asyncio.run_coroutine_threadsafe(coro, self._loop)
        return future.result(timeout=timeout)

    async def _get_current_pose_async(self):
        kin = await self._robot.get_kin_data()
        return kin['actual_tcp_pose']

    def _get_current_pose(self):
        return self._run_async(self._get_current_pose_async(), timeout=5.0)

    async def _wait_for_pose_async(self, target_pose, pos_threshold=0.010,
                                   rot_threshold=0.08, timeout=15.0):
        start_time = time.monotonic()
        while time.monotonic() - start_time < timeout:
            current = await self._get_current_pose_async()
            dx = current['x'] - target_pose['x']
            dy = current['y'] - target_pose['y']
            dz = current['z'] - target_pose['z']
            pos_error = math.sqrt(dx * dx + dy * dy + dz * dz)

            drx = abs(current['rx'] - target_pose['rx'])
            dry = abs(current['ry'] - target_pose['ry'])
            drz = abs(current['rz'] - target_pose['rz'])
            rot_error = max(drx, dry, drz)

            if pos_error < pos_threshold and rot_error < rot_threshold:
                return True
            await asyncio.sleep(0.05)
        return False

    def _set_claw(self, force, amplitude, wait=1.5):
        if self._robot is None:
            self.get_logger().warn('机械臂未连接，跳过夹爪控制')
            return

        async def _do():
            self._robot.set_claw(force, amplitude)
            await asyncio.sleep(wait)

        self._run_async(_do(), timeout=wait + 2.0)

    def _movej(self, pose, a=MOVEJ_ACC, v=MOVEJ_SPEED, t=0, r=0, wait_timeout=25.0):
        async def _do():
            await self._robot.movej(pose, a, v, t, r)
            ok = await self._wait_for_pose_async(pose, timeout=wait_timeout)
            if not ok:
                raise TimeoutError('movej 等待末端到位超时')

        self._run_async(_do(), timeout=wait_timeout + 5.0)

    def _movel(self, pose, a=MOVEL_ACC, v=MOVEL_SPEED, t=0, r=0, wait_timeout=20.0):
        async def _do():
            await self._robot.movel(pose, a, v, t, r)
            ok = await self._wait_for_pose_async(pose, timeout=wait_timeout)
            if not ok:
                raise TimeoutError('movel 等待末端到位超时')

        self._run_async(_do(), timeout=wait_timeout + 5.0)

    def _reset_sys(self):
        """stop_sys → start_sys 重置机器人状态机，用于清除 MotorMode 报错。"""
        if self._robot is None:
            print('[WARN] 机械臂未连接')
            return
        print('[RESET] 正在重置机器人状态机...')

        async def _do():
            try:
                await self._robot.stop_sys()
                print('[RESET] stop_sys 完成')
            except Exception as exc:
                print(f'[RESET] stop_sys 失败（忽略）: {exc}')
            await asyncio.sleep(1.0)
            await self._robot.start_sys()
            print('[RESET] start_sys 完成，机器人已就绪')

        try:
            self._run_async(_do(), timeout=15.0)
        except Exception as exc:
            print(f'[RESET] 重置失败: {exc}')

    def _go_home(self):
        if self._robot is None:
            print('[WARN] 机械臂未连接')
            return
        print('[HOME] 回零位...')

        async def _do():
            await self._robot.movej(HOME_JOINTS, MOVEJ_ACC, MOVEJ_SPEED, 0, 0)

        self._run_async(_do(), timeout=30.0)
        print('[HOME] 完成')

    def orient(self):
        """在当前位置原地旋转到固定抓取姿态，抓取前单独调用。"""
        if self._robot is None:
            print('[WARN] 机械臂未连接')
            return
        if self._busy:
            print('[WARN] 机械臂正忙')
            return
        if GRASP_FIXED_RX is None and GRASP_FIXED_RY is None and GRASP_FIXED_RZ is None:
            print('[WARN] 未设置固定姿态（GRASP_FIXED_RX/RY/RZ 均为 None），无需旋转')
            return

        self._busy = True
        try:
            current = self._get_current_pose()
            rx, ry, rz = self._resolve_orientation(current)
            orient_pose = {
                'x': current['x'], 'y': current['y'], 'z': current['z'],
                'rx': rx, 'ry': ry, 'rz': rz,
            }
            print(f'[ORIENT] 原地旋转到: rx={rx:.3f} ry={ry:.3f} rz={rz:.3f}')
            self._movej(orient_pose)
            print('[ORIENT] 旋转完成，可执行 grasp')
        except Exception as exc:
            print(f'[ERROR] 旋转异常: {exc}')
        finally:
            self._busy = False

    def _get_stable_target(self):
        now = time.monotonic()
        with self._target_lock:
            samples = [s for s in self._target_history if now - s[0] <= STABILITY_WINDOW_SEC]

        if not samples:
            return None, '尚未收到目标坐标'

        latest_age = now - samples[-1][0]
        if latest_age > TARGET_TIMEOUT_SEC:
            return None, f'目标坐标已过期 {latest_age:.2f}s'

        if len(samples) < MIN_TARGET_SAMPLES:
            return None, f'稳定样本不足 {len(samples)}/{MIN_TARGET_SAMPLES}'

        points = np.array([[s[1], s[2], s[3]] for s in samples], dtype=np.float64)
        mean = np.mean(points, axis=0)
        std = np.std(points, axis=0)

        if std[0] * 1000.0 > MAX_STD_XY_MM or std[1] * 1000.0 > MAX_STD_XY_MM:
            return None, (
                f'目标横向抖动过大 std_xy=({std[0]*1000:.1f},{std[1]*1000:.1f})mm'
            )
        if std[2] * 1000.0 > MAX_STD_Z_MM:
            return None, f'目标深度抖动过大 std_z={std[2]*1000:.1f}mm'

        return {
            'mean': mean,
            'std': std,
            'count': len(samples),
            'age': latest_age,
        }, None

    @staticmethod
    def _within_workspace(point):
        x, y, z = point
        return (
            WORKSPACE_X[0] <= x <= WORKSPACE_X[1] and
            WORKSPACE_Y[0] <= y <= WORKSPACE_Y[1] and
            WORKSPACE_Z[0] <= z <= WORKSPACE_Z[1]
        )

    def _format_pose_mm(self, point):
        return f'X={point[0]*1000:.1f} Y={point[1]*1000:.1f} Z={point[2]*1000:.1f} mm'

    def print_status(self):
        stable, reason = self._get_stable_target()
        if stable is None:
            print(f'  当前状态: {reason}')
            return

        mean = stable['mean']
        std = stable['std']
        grasp = np.array([
            mean[0] + self.bias_x,
            mean[1] + self.bias_y,
            mean[2] + self.bias_z,
        ])
        print(f'  稳定样本数: {stable["count"]}  最新延迟: {stable["age"]*1000:.0f} ms')
        print(f'  视觉均值: {self._format_pose_mm(mean)}')
        print(f'  标准差: X={std[0]*1000:.2f} Y={std[1]*1000:.2f} Z={std[2]*1000:.2f} mm')
        print(f'  抓取偏置后: {self._format_pose_mm(grasp)}')
        print(
            f'  当前偏置: bx={self.bias_x*1000:.1f} '
            f'by={self.bias_y*1000:.1f} bz={self.bias_z*1000:.1f} mm'
        )
        print(f'  工作空间检查: {"通过" if self._within_workspace(grasp) else "超范围"}')

    def _print_position_error(self, label, target, actual_pose):
        """打印视觉目标坐标与实际 TCP 坐标的差值，用于标定误差分析。"""
        ax, ay, az = actual_pose['x'], actual_pose['y'], actual_pose['z']
        dx = (ax - target[0]) * 1000.0
        dy = (ay - target[1]) * 1000.0
        dz = (az - target[2]) * 1000.0
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        print(f'[{label}] 视觉目标:  {self._format_pose_mm(target)}')
        print(f'[{label}] 实际 TCP:  X={ax*1000:.1f} Y={ay*1000:.1f} Z={az*1000:.1f} mm')
        print(f'[{label}] 位置误差:  dX={dx:+.1f}  dY={dy:+.1f}  dZ={dz:+.1f}  |err|={dist:.1f} mm')

    def _resolve_orientation(self, current_pose):
        """返回实际使用的 rx/ry/rz：优先用固定值，未设置则沿用当前末端姿态。"""
        rx = GRASP_FIXED_RX if GRASP_FIXED_RX is not None else current_pose['rx']
        ry = GRASP_FIXED_RY if GRASP_FIXED_RY is not None else current_pose['ry']
        rz = GRASP_FIXED_RZ if GRASP_FIXED_RZ is not None else current_pose['rz']
        return rx, ry, rz

    def _build_poses(self, target, rx, ry, rz):
        approach = {'x': float(target[0]), 'y': float(target[1]),
                    'z': float(target[2] + APPROACH_HEIGHT), 'rx': rx, 'ry': ry, 'rz': rz}
        grasp    = {'x': float(target[0]), 'y': float(target[1]),
                    'z': float(target[2]),                         'rx': rx, 'ry': ry, 'rz': rz}
        lift     = {'x': float(target[0]), 'y': float(target[1]),
                    'z': float(target[2] + LIFT_HEIGHT),           'rx': rx, 'ry': ry, 'rz': rz}
        return approach, grasp, lift

    def execute_probe(self):
        """探针模式：移动到抓取点但不闭合夹爪，读回实际 TCP 并打印误差，然后退回接近点。
        用于在不抓取物体的情况下验证相机坐标精度。"""
        if self._robot is None:
            print('[WARN] 机械臂未连接')
            return
        if self._busy:
            print('[WARN] 上一次动作还未完成')
            return

        stable, reason = self._get_stable_target()
        if stable is None:
            print(f'[WARN] 目标不可用: {reason}')
            return

        mean = stable['mean']
        target = np.array([mean[0] + self.bias_x, mean[1] + self.bias_y, mean[2] + self.bias_z])

        if not self._within_workspace(target):
            print(f'[WARN] 目标超出工作空间: {self._format_pose_mm(target)}')
            return

        self._busy = True
        print('\n' + '=' * 60)
        print(f'[PROBE] 视觉均值: {self._format_pose_mm(mean)}')
        print(f'[PROBE] 偏置后目标: {self._format_pose_mm(target)}')

        try:
            current = self._get_current_pose()
            rx, ry, rz = self._resolve_orientation(current)
            print(f'[INFO] 抓取姿态: rx={rx:.3f} ry={ry:.3f} rz={rz:.3f}'
                  f'{"（固定）" if GRASP_FIXED_RX is not None else "（当前末端）"}')
            approach, grasp, _ = self._build_poses(target, rx, ry, rz)

            print(f'[1/4] movej 到接近点: {self._format_pose_mm([approach["x"], approach["y"], approach["z"]])}')
            self._movej(approach)

            print(f'[2/4] movel 下压到探测点: {self._format_pose_mm([grasp["x"], grasp["y"], grasp["z"]])}')
            self._movel(grasp)

            print('[3/4] 读取实际 TCP 位置...')
            actual = self._get_current_pose()
            self._print_position_error('PROBE', target, actual)

            print('[4/4] 退回接近点...')
            self._movel(approach)
            print('[PROBE] 探测完成，末端已退回接近点')
        except Exception as exc:
            print(f'[ERROR] 探测异常: {exc}')
        finally:
            self._busy = False

    def execute_grasp(self):
        if self._robot is None:
            print('[WARN] 机械臂未连接')
            return
        if self._busy:
            print('[WARN] 上一次抓取还未完成')
            return

        stable, reason = self._get_stable_target()
        if stable is None:
            print(f'[WARN] 目标不可抓取: {reason}')
            return

        mean = stable['mean']
        std = stable['std']
        target = np.array([
            mean[0] + self.bias_x,
            mean[1] + self.bias_y,
            mean[2] + self.bias_z,
        ])

        if not self._within_workspace(target):
            print(f'[WARN] 目标超出工作空间: {self._format_pose_mm(target)}')
            return

        self._busy = True
        print('\n' + '=' * 60)
        print(f'[GRASP] 视觉均值: {self._format_pose_mm(mean)}')
        print(
            f'[GRASP] 稳定性: std='
            f'({std[0]*1000:.2f}, {std[1]*1000:.2f}, {std[2]*1000:.2f}) mm'
        )
        print(
            f'[GRASP] 当前偏置: bx={self.bias_x*1000:.1f} '
            f'by={self.bias_y*1000:.1f} bz={self.bias_z*1000:.1f} mm'
        )
        print(f'[GRASP] 偏置后抓取点: {self._format_pose_mm(target)}')

        try:
            current = self._get_current_pose()
            rx, ry, rz = self._resolve_orientation(current)
            print(f'[INFO] 抓取姿态: rx={rx:.3f} ry={ry:.3f} rz={rz:.3f}'
                  f'{"（固定）" if GRASP_FIXED_RX is not None else "（当前末端）"}')

            approach, grasp_pose, _ = self._build_poses(target, rx, ry, rz)

            print('[1/6] 打开夹爪...')
            self._set_claw(CLAW_OPEN_FORCE, CLAW_OPEN_AMP, wait=1.5)

            print(f'[2/6] movej 到接近点: {self._format_pose_mm([approach["x"], approach["y"], approach["z"]])}')
            self._movej(approach)

            print(f'[3/6] movel 直线下压到抓取点: {self._format_pose_mm([grasp_pose["x"], grasp_pose["y"], grasp_pose["z"]])}')
            self._movel(grasp_pose)

            # 读回实际 TCP，与视觉目标对比（运动误差通常 <1mm；若偏大说明标定或深度有问题）
            actual_at_grasp = self._get_current_pose()
            self._print_position_error('GRASP', target, actual_at_grasp)

            print('[4/6] 闭合夹爪...')
            self._set_claw(CLAW_CLOSE_FORCE, CLAW_CLOSE_AMP, wait=2.0)

            # 用实际 TCP 位置构造提升点，避免 movel 因姿态修正产生向下分量
            actual_grasp = self._get_current_pose()
            lift_from_actual = {
                'x': actual_grasp['x'],
                'y': actual_grasp['y'],
                'z': actual_grasp['z'] + LIFT_HEIGHT,
                'rx': actual_grasp['rx'],
                'ry': actual_grasp['ry'],
                'rz': actual_grasp['rz'],
            }
            print(f'[5/6] 抬起到提升点: {self._format_pose_mm([lift_from_actual["x"], lift_from_actual["y"], lift_from_actual["z"]])}')
            self._movel(lift_from_actual)

            print('[6/6] 抓取完成，已保持在提升点上方')
            print('[DONE] 如需回零位，请输入 home')
        except Exception as exc:
            print(f'[ERROR] 抓取异常: {exc}')
        finally:
            self._busy = False


def spin_thread(node):
    rclpy.spin(node)


def main():
    parser = argparse.ArgumentParser(description='视觉抓取执行器（支持 bx/by/bz 启动参数）')
    parser.add_argument(
        '--bx',
        type=float,
        default=DEFAULT_GRASP_BIAS_X,
        help='抓取 X 偏置，单位 m，默认值沿用当前代码设置',
    )
    parser.add_argument(
        '--by',
        type=float,
        default=DEFAULT_GRASP_BIAS_Y,
        help='抓取 Y 偏置，单位 m，默认值沿用当前代码设置',
    )
    parser.add_argument(
        '--bz',
        type=float,
        default=DEFAULT_GRASP_BIAS_Z,
        help='抓取 Z 偏置，单位 m，默认值沿用当前代码设置',
    )
    cli_args = parser.parse_args()

    rclpy.init()
    node = GraspExecutor(cli_args.bx, cli_args.by, cli_args.bz)

    thread = threading.Thread(target=spin_thread, args=(node,), daemon=True)
    thread.start()

    print('=' * 64)
    print('  视觉抓取执行器（cube 抓取版）')
    print('=' * 64)
    print(
        f'  启动偏置: bx={cli_args.bx*1000:.1f}mm '
        f'by={cli_args.by*1000:.1f}mm bz={cli_args.bz*1000:.1f}mm'
    )
    print('  orient         — 原地旋转到固定抓取姿态（抓取前先执行）')
    print('  Enter / grasp  — 执行一次抓取')
    print('  probe          — 探针模式：移动到抓取点但不夹取，打印位置误差后退回')
    print('  status         — 查看稳定目标和抓取点')
    print('  reset          — 重置机器人状态机（清除 MotorMode 报错）')
    print('  home           — 机械臂回零位')
    print('  q / quit       — 退出')
    print('=' * 64)
    print('等待机械臂连接（约 5 秒）...\n')
    time.sleep(5)

    while rclpy.ok():
        try:
            cmd = input('>>> ').strip().lower()
        except (EOFError, KeyboardInterrupt):
            break

        if cmd in ('q', 'quit', 'exit'):
            break
        if cmd == 'home':
            node._go_home()
        elif cmd == 'reset':
            node._reset_sys()
        elif cmd == 'orient':
            node.orient()
        elif cmd == 'status':
            node.print_status()
        elif cmd == 'probe':
            node.execute_probe()
        elif cmd in ('', 'grasp'):
            node.execute_grasp()
        else:
            print('  未知命令，可用: orient / status / grasp / probe / reset / home / q')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
