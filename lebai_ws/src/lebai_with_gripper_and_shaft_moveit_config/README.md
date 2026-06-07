# lebai_with_gripper_and_shaft_moveit_config

乐白 LM3 机械臂 + 夹爪 + 轴系 + 导轨的 MoveIt 2 配置包。

## 概述

本包为 Lebai LM3 六轴机械臂提供完整的 MoveIt 2 运动规划配置，包含导轨（线性移动关节）、夹爪和被检测轴系的场景描述。支持仿真 demo 和真实硬件两种启动模式。

## 目录结构

```
├── config/
│   ├── initial_positions.yaml          # ros2_control 初始关节位置
│   ├── joint_limits.yaml               # 关节速度/加速度限制
│   ├── kinematics.yaml                 # 运动学求解器配置（KDL）
│   ├── lm3_with_shaft.srdf             # 语义描述（含 rail 规划组）
│   ├── lm3_with_shaft_no_rail.srdf     # 语义描述（无 rail，真实机械臂备用）
│   ├── lm3_with_shaft.urdf.xacro       # URDF 入口 xacro
│   ├── lm3_with_shaft.ros2_control.xacro  # ros2_control 硬件接口定义
│   ├── moveit_controllers.yaml         # 仿真模式 MoveIt 控制器映射
│   ├── moveit_controllers_real.yaml    # 真实硬件 MoveIt 控制器映射
│   ├── ompl_planning.yaml              # OMPL 规划器参数
│   ├── pilz_cartesian_limits.yaml      # Pilz 笛卡尔限制
│   ├── ros2_controllers.yaml           # ros2_control 控制器定义
│   ├── sensors_3d.yaml                 # 3D 传感器配置
│   └── moveit.rviz                     # RViz 默认配置
├── launch/
│   ├── demo.launch.py                  # 仿真 demo（含导轨，可规划所有关节）
│   ├── real_robot.launch.py            # 真实硬件（导轨可视化，不启动导轨控制）
│   ├── move_group.launch.py            # 单独启动 move_group
│   ├── moveit_rviz.launch.py           # 单独启动 RViz
│   ├── rsp.launch.py                   # robot_state_publisher
│   ├── spawn_controllers.launch.py     # 启动 ros2_control 控制器
│   ├── static_virtual_joint_tfs.launch.py  # 虚拟关节静态 TF
│   ├── setup_assistant.launch.py       # MoveIt Setup Assistant
│   └── warehouse_db.launch.py          # Warehouse 数据库
├── scripts/
│   └── rail_joint_publisher.py         # 导轨关节状态发布节点（真实硬件模式用）
├── CMakeLists.txt
└── package.xml
```

## 规划组

| 规划组 | 关节 | 说明 |
|--------|------|------|
| manipulator | joint_1 ~ joint_6 | 六轴机械臂主体 |
| gripper | gripper_r_joint1 | 平行夹爪 |
| rail | rail_joint | 线性导轨（prismatic） |

## 启动命令

### 仿真 Demo（含导轨规划）

```bash
ros2 launch lebai_with_gripper_and_shaft_moveit_config demo.launch.py
```

### 真实机械臂（导轨仅可视化）

```bash
ros2 launch lebai_with_gripper_and_shaft_moveit_config real_robot.launch.py robot_ip:=10.20.17.1
```

## 导轨参数

| 参数 | 值 |
|------|-----|
| 关节类型 | prismatic |
| 运动方向 | 世界坐标系 X 轴 |
| 行程范围 | 0 ~ 1.19 m |
| 初始位置 | 0.18 m（机械臂在世界原点） |
| 最大速度 | 0.5 m/s |
| 最大加速度 | 1.0 m/s² |
| 导轨宽度 | 80 mm |
| 滑块安装面高度 | 84 mm（距导轨底部） |

## 版本历程

### v1.0.0 - 2026-05-16

- 新增线性导轨支持：在 URDF 中添加 `rail_base_link`、`rail_slider_link` 和 `rail_joint`（prismatic）
- 新增 `rail` 独立规划组，与 manipulator/gripper 分离
- 新增 `rail_controller`（JointTrajectoryController）
- 新增 `rail_joint_publisher.py` 节点，用于真实硬件模式下发布导轨固定状态
- 新增 `lm3_with_shaft_no_rail.srdf` 备用语义描述
- 更新 `real_robot.launch.py`：使用带导轨 URDF 可视化，不启动导轨控制器
- 更新 `joint_limits.yaml`、`ros2_controllers.yaml`、`moveit_controllers.yaml`、`initial_positions.yaml`、`ros2_control.xacro` 以支持 rail_joint
