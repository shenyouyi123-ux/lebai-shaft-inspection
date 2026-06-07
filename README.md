# 基于乐白机械臂的轴系巡检系统

> 基于 Lebai LM3 机械臂、奥比中光 Gemini Pro 深度相机的轴系智能巡检与传感器抓取开源项目。

集成 ArUco 标签识别、YOLOv8 目标检测、深度相机三维定位、手眼标定、机械臂运动规划、视觉引导抓取，完成从设备识别 → 巡检拍照 → 抓取传感器 → 测量轴承座 → 归位的全流程闭环。

---

## 整体流程

```
[ArUco 设备识别]                       [按轨迹点拍数显温度计]
  设备 ID = 0                            ↓
       ↓                          [移动到轴承座前方]
[启动巡检流程]  ─────────────────────────►
                                         ↓
[传感器归位] ◄──── [测量轴承座] ◄──── [抓取支架上的传感器]
                                  (传感器表面贴 ArUco)
```

每一步都已在实物机械臂 + 实物相机上跑通。

---

## 硬件 / 环境要求

| 项目 | 配置 |
|---|---|
| 操作系统 | Ubuntu 22.04 |
| ROS2 | Humble |
| 机械臂 | Lebai LM3 |
| 深度相机 | Orbbec Gemini Pro |
| Python | 3.10 |
| 关键依赖 | `ultralytics` (YOLOv8), `opencv-python`, `opencv-contrib-python`, `nest_asyncio`, `lebai_sdk`, `numpy`, `pyyaml` |

---

## 仓库结构

```
lebai-shaft-inspection/
├── gemini_depth_ws/              # 视觉识别 ROS2 工作空间
│   ├── ArUco/                    # ArUco 标签生成 / 检测脚本
│   ├── src/yolo_detector/        # YOLO + ArUco + 深度三维定位 ROS2 节点
│   ├── models/                   # YOLOv8n 预训练权重
│   ├── runs_detect/inspection_3class/    # 巡检 3 类模型权重 (best.pt) + 训练曲线
│   ├── grasp_executor.py         # 视觉引导抓取脚本
│   ├── test_vision.py            # 手动测试 YOLO + 深度
│   └── *.md                      # Gemini 相机操作 / 抓取指南 / 标定测试流程
│
├── lebai_ws/                     # 机械臂控制 ROS2 工作空间
│   └── src/
│       ├── lebai_inspection_system/      # 巡检主流程节点（轨迹点、拍照触发）
│       ├── lebai_vision_grasp/           # 视觉引导抓取（含 MoveIt 编排）
│       ├── lebai_gripper_bridge/         # 夹爪桥接节点
│       ├── temperature_probe_inspection/ # 温度探针巡检
│       ├── inspection_sim/               # 仿真环境（urdf + launch）
│       ├── lebai_with_gripper_and_shaft_moveit_config/  # MoveIt 配置（含夹爪 + 轴系）
│       ├── shaft_v1/                     # 轴系 ROS2 包（urdf 集成版）
│       └── scripts/                      # 机械臂常用动作脚本（开始/停止/示教等）
│
├── shaft/                        # 轴系 URDF 模型 (catkin 风格独立目录)
│   ├── urdf/shaft.urdf
│   ├── meshes/                   # STL 网格
│   ├── launch/display.launch     # RViz 显示
│   └── launch/gazebo.launch
│
├── calibration/biaoding3/        # 手眼标定结果
│   ├── result.yaml               # 4×4 cam→hand 变换矩阵（YAML 格式）
│   ├── T.npy                     # 同一矩阵的 numpy 格式
│   └── biaoding.py / kongzhi.py / paishe.py   # 标定采集 / 计算脚本
│
├── README.md
├── LICENSE
└── .gitignore
```

> 注：第三方依赖（`lebai-ros-sdk`、`OrbbecSDK_ROS2`）**不打包进仓库**，安装步骤里说明了如何 clone 它们。

---

## 安装

### 1. 克隆仓库

```bash
cd ~
git clone https://github.com/shenyouyi123-ux/lebai-shaft-inspection.git
cd lebai-shaft-inspection
```

> ⚠️ 默认配置假定仓库放在 `~/lebai-shaft-inspection/`。如果你 clone 到其它位置，需要修改 `gemini_depth_ws/src/yolo_detector/yolo_detector/yolo_detector_*.py` 顶部的 `DEFAULT_MODEL_PATH` 和 `DEFAULT_T_CAM2HAND_PATH`，或在启动节点时通过 ROS 参数覆盖。

### 2. 安装系统依赖

```bash
# ROS2 Humble (略，参考官方文档)

# 编译 / 视觉相关
sudo apt update
sudo apt install -y \
    python3-colcon-common-extensions \
    python3-rosdep \
    libusb-1.0-0-dev libgflags-dev libgoogle-glog-dev libeigen3-dev \
    ros-humble-cv-bridge ros-humble-image-transport \
    ros-humble-moveit ros-humble-rqt*

# Python 包
pip install ultralytics opencv-python opencv-contrib-python numpy pyyaml nest_asyncio
```

### 3. 安装乐白机械臂 SDK

```bash
# Python SDK
pip install lebai_sdk

# ROS2 SDK（编译用）
cd ~/lebai-shaft-inspection/lebai_ws/src
git clone https://github.com/lebai-robotics/lebai-ros-sdk.git
```

### 4. 安装 Orbbec 相机驱动

```bash
cd ~/lebai-shaft-inspection/gemini_depth_ws/src
# 选其一（推荐 OrbbecSDK_ROS2 新版）
git clone https://github.com/orbbec/OrbbecSDK_ROS2.git
# 老版本 Astra 驱动：
# git clone https://github.com/orbbec/ros2_astra_camera.git
```

按官方说明配置 udev 规则，否则相机没有访问权限。

### 5. 编译两个工作空间

```bash
# 视觉识别工作空间
cd ~/lebai-shaft-inspection/gemini_depth_ws
colcon build --symlink-install
source install/setup.bash

# 机械臂工作空间
cd ~/lebai-shaft-inspection/lebai_ws
colcon build --symlink-install
source install/setup.bash
```

建议把这两个 `source ... setup.bash` 加到 `~/.bashrc`。

---

## 快速上手

### A. 仅测试视觉识别（不动机械臂）

```bash
# 1. 启动 Gemini 相机
ros2 launch orbbec_camera gemini_pro.launch.py     # 视具体驱动而定

# 2. 启动 ArUco 检测窗口（识别设备 ID）
ros2 run yolo_detector aruco_detector

# 3. 启动 YOLO 检测窗口（识别温度计 / 支架 / 轴承座）
ros2 launch yolo_detector yolo_detector_stage2.launch.py enable_robot:=false
```

`enable_robot:=false` 表示不连接机械臂、不计算 base 系坐标，只用来调相机和模型。

### B. 完整巡检流程（连接机械臂）

```bash
# 终端 1：启动相机
ros2 launch orbbec_camera gemini_pro.launch.py

# 终端 2：启动巡检主节点（默认连机械臂 10.20.17.1）
ros2 launch lebai_inspection_system inspection.launch.py

# 终端 3（可选）：可视化
rviz2 -d ~/lebai-shaft-inspection/lebai_ws/src/lebai_with_gripper_and_shaft_moveit_config/launch/moveit.rviz
```

详细操作步骤请看：

- 巡检主流程：[lebai_ws/src/巡检流程操作说明.md](lebai_ws/src/巡检流程操作说明.md)
- 视觉引导抓取：[lebai_ws/src/lebai_vision_grasp/操作说明.md](lebai_ws/src/lebai_vision_grasp/操作说明.md)
- 抓取问题排查：[lebai_ws/src/lebai_vision_grasp/抓取排查.md](lebai_ws/src/lebai_vision_grasp/抓取排查.md)
- 温度测量思路：[lebai_ws/src/温度测量思路.md](lebai_ws/src/温度测量思路.md)
- 巡检点示教：[lebai_ws/src/lebai_inspection_system/机械臂巡检点操作.md](lebai_ws/src/lebai_inspection_system/机械臂巡检点操作.md)
- 抓取功能详解：[gemini_depth_ws/GRASP_GUIDE.md](gemini_depth_ws/GRASP_GUIDE.md)
- 手眼标定后测试：[gemini_depth_ws/手眼标定后测试流程.md](gemini_depth_ws/手眼标定后测试流程.md)
- 相机操作：[gemini_depth_ws/Gemini相机操作指南.md](gemini_depth_ws/Gemini相机操作指南.md)

---

## 关键参数

机械臂、相机内参、模型路径都用 ROS 参数暴露，可以在 launch 时覆盖：

```bash
ros2 launch yolo_detector yolo_detector_stage2.launch.py \
    model_path:=/path/to/your/best.pt \
    t_cam2hand_path:=/path/to/your/calibration.yaml \
    robot_ip:=192.168.1.100 \
    confidence:=0.3 \
    enable_robot:=false
```

---

## 手眼标定

仓库内 `calibration/biaoding3/result.yaml` 是作者实验台上 LM3 + Gemini Pro 的标定结果，**仅供参考**，请用自己的标定流程重新生成：

- 标定原理与脚本：参考 `calibration/biaoding3/biaoding.py`、`paishe.py`、`kongzhi.py`
- 替换路径：标定结果生成后，更新 launch 文件的 `t_cam2hand_path` 参数即可

---

## 模型训练

`gemini_depth_ws/runs_detect/inspection_3class/` 提供了已训练好的 3 类巡检模型权重：

| 类别 | 说明 |
|---|---|
| `gauge` | 数显温度计 |
| `bracket` | 传感器支架 |
| `bearing` | 轴承座 |

如果你想用自己的数据重新训练（数据集不随仓库发布），参考 `runs_detect/inspection_3class/args.yaml` 里的训练参数：

```bash
yolo detect train \
    data=path/to/your/dataset.yaml \
    model=gemini_depth_ws/models/yolov8n.pt \
    epochs=100 imgsz=1280 conf=0.15
```

---

## 常见问题

**Q：相机识别不到？**
A：先确认 `ls /dev/video*` 能看到设备；其次检查 udev 规则；最后确认 `ros2 topic list` 看到 `/camera/color/image_raw` 等话题。

**Q：YOLO 识别不到温度计 / 支架？**
A：默认 `confidence=0.15` 已经很低了，仍然识别不到通常是模型与你环境差异太大。建议自己采集数据微调。

**Q：手眼标定结果不准？**
A：标定结果对相机安装姿态非常敏感，更换相机或重新固定相机后必须重做标定。`calibration/biaoding3/` 的结果只对作者的实验台有效。

**Q：机械臂连不上？**
A：默认 IP 是 `10.20.17.1`，请改成你机械臂的真实 IP（在 launch 里 `robot_ip:=...`）。

---

## 致谢

本项目基于以下开源软件构建：

- [Lebai ROS SDK](https://github.com/lebai-robotics/lebai-ros-sdk) — 乐白机械臂官方 ROS2 驱动
- [OrbbecSDK_ROS2](https://github.com/orbbec/OrbbecSDK_ROS2) — 奥比中光官方 ROS2 SDK
- [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics) — YOLO 目标检测
- [OpenCV](https://opencv.org/) — ArUco 检测与图像处理
- [MoveIt 2](https://moveit.ros.org/) — 机械臂运动规划

---

## 许可

本项目采用 [MIT License](LICENSE) 开源。

---

## 作者

[shenyouyi123-ux](https://github.com/shenyouyi123-ux)

如有问题或建议，欢迎在 GitHub 提 [Issue](https://github.com/shenyouyi123-ux/lebai-shaft-inspection/issues)。
