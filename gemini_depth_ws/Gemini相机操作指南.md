# Gemini 深度相机操作指南

> 相机型号：ORBBEC Gemini | 系统：Ubuntu | ROS2 Humble  
> 工作空间：`~/gemini_depth_ws`  
> 序列号：AY23B520053

---

## 一、硬件连接

1. 用 USB Type-C 线将相机连接到电脑 **USB 3.0 口**（蓝色口）
2. 确认系统识别到设备：
```bash
lsusb | grep -i 2bc5
```
看到 `ID 2bc5:xxxx` 说明连接正常。

---

## 二、环境依赖（首次使用）

### 安装系统依赖
```bash
sudo apt update && sudo apt install -y \
  libgflags-dev libgoogle-glog-dev libusb-1.0-0-dev libeigen3-dev \
  nlohmann-json3-dev \
  ros-humble-image-geometry ros-humble-camera-info-manager \
  ros-humble-image-transport ros-humble-image-publisher
```

### 安装 libuvc
```bash
git clone https://github.com/libuvc/libuvc.git ~/libuvc
cd ~/libuvc && mkdir build && cd build
cmake .. && make -j4
sudo make install && sudo ldconfig
```

### 安装 USB 设备权限规则
```bash
cd ~/gemini_depth_ws/src/ros2_astra_camera/astra_camera/scripts
sudo bash install.sh
sudo udevadm control --reload-rules && sudo udevadm trigger
```
完成后**重新插拔 USB 线**。

---

## 三、编译（首次使用或更新代码后）

```bash
cd ~/gemini_depth_ws
source /opt/ros/humble/setup.bash
colcon build --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release
```

编译成功输出：`Summary: 2 packages finished`

---

## 四、启动相机

```bash
cd ~/gemini_depth_ws
source /opt/ros/humble/setup.bash
source ./install/setup.bash
ros2 launch astra_camera gemini.launch.xml
```

启动成功标志：终端出现 `device started.`

---

## 五、可视化（RViz2）

新开终端：
```bash
cd ~/gemini_depth_ws
source /opt/ros/humble/setup.bash
source ./install/setup.bash
rviz2
```

RViz2 设置：
1. `Global Options` → `Fixed Frame` 改为 `camera_color_frame`
2. 点 `Add` → `By topic` 添加话题：
   - `/camera/color/image_raw` → `Image`（彩色画面）
   - `/camera/depth/image_raw` → `Image`（深度图）
   - `/camera/depth/points` → `PointCloud2`（点云）
3. 每个话题的 `Reliability Policy` 改为 **Best Effort**

---

## 六、关闭相机

| 操作 | 方法 |
|------|------|
| 关闭相机节点 | 在启动终端按 `Ctrl + C` |
| 关闭 RViz2 | 在 RViz2 终端按 `Ctrl + C`，或直接关闭窗口 |
| 拔出相机 | 节点关闭后再拔 USB 线 |

异常退出后再次启动卡住，执行：
```bash
source ~/gemini_depth_ws/install/setup.bash
ros2 run astra_camera cleanup_shm_node
```
然后重新启动。

---

## 七、常用验证命令

```bash
source /opt/ros/humble/setup.bash && source ~/gemini_depth_ws/install/setup.bash

# 查看所有话题
ros2 topic list

# 查看帧率（正常约 30Hz）
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /camera/color/image_raw

# 查看设备信息
ros2 service call /camera/get_device_info astra_camera_msgs/srv/GetDeviceInfo '{}'

# 查看相机内参
ros2 topic echo /camera/depth/camera_info
ros2 topic echo /camera/color/camera_info
```

---

## 八、相机规格参数

| 参数 | 值 |
|------|----|
| 接口 | USB 3.0 Type-C |
| 工作距离 | 0.25 ~ 2.5m |
| 深度分辨率 | 最高 1280x800@30fps |
| 彩色分辨率 | 最高 1920x1080@30fps |
| 深度 FOV（水平/垂直） | 67.9° / 45.3° |
| 彩色 FOV（水平/垂直） | 71.5° / 56.7° |
| 激光波长 | 940nm |
| 尺寸 | 68.6 x 22.35 x 14.8mm |

---

## 九、常见问题

| 现象 | 原因 | 解决 |
|------|------|------|
| `lsusb` 找不到设备 | USB 线或接口问题 | 换 USB 3.0 口或换线 |
| 启动卡住不动 | 异常退出留下信号量 | 执行 `cleanup_shm_node` 后重启 |
| RViz2 无图像 | QoS 不匹配 | Reliability Policy 改为 Best Effort |
| 编译报 nlohmann/json.hpp | 缺少依赖 | `sudo apt install nlohmann-json3-dev` |
