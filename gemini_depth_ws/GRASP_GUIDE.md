# 视觉抓取操作指南

## 当前方案

当前工作区已经切到以下链路：

```text
Orbbec Gemini 相机
  ├─ /camera/color/image_raw
  ├─ /camera/depth/image_raw
  └─ /camera/color/camera_info
          ↓
yolo_detector_stage2.py
  ├─ YOLOv8 检测 cube
  ├─ 框内深度中值测距
  ├─ 相机坐标 Cam XYZ
  ├─ 手眼矩阵 + 机械臂实时 TCP → 基座坐标 Base XYZ
  └─ 发布 /target_position (PointStamped, frame_id=base_link, 单位 mm)
          ↓
grasp_executor.py
  ├─ 订阅 /target_position
  ├─ 做稳定性与新鲜度判断
  ├─ 加抓取偏置 X/Y/Z
  └─ 用 lebai SDK 执行 movej / movel / set_claw
```

说明：
- 当前视觉主节点是 `yolo_detector_stage2`，不是旧版 `yolo_detector_node.py`
- 当前抓取执行器是纯 lebai SDK 方案，不依赖 MoveIt Python
- 相机安装方向即使接近反装，只要手眼标定是按当前真实安装状态完成，就不需要额外手工翻轴

---

## 启动顺序

每个新终端都先执行：

```bash
source /opt/ros/humble/setup.bash
source ~/lebai_ws/install/setup.bash
source ~/gemini_depth_ws/install/setup.bash
```

### 终端 1：启动相机

```bash
ros2 launch astra_camera gemini.launch.xml
```

### 终端 2：启动视觉节点

```bash
cd ~/gemini_depth_ws
source install/setup.bash
ros2 run yolo_detector yolo_detector_stage2
```

如果你更喜欢 launch：

```bash
ros2 launch yolo_detector yolo_detector_stage2.launch.py
```

### 终端 3：启动抓取执行器

```bash
cd ~/gemini_depth_ws
source install/setup.bash
python3 grasp_executor.py
```

---

## 视觉节点状态判断

`yolo_detector_stage2` 窗口底部状态栏最重要：

- `depth: /camera/depth/image_raw`
  说明深度正常收到
- `info: OK`
  说明相机内参已收到
- `base: ROBOT TF`
  说明机械臂 TCP 已接入，正在用实时末端位姿算基座坐标

画面中：

- 绿色框上方显示 `Cam: X Y Z`
- 绿色框下方显示 `Base: X Y Z`

只有这两个都稳定显示，才建议执行抓取。

---

## 抓取执行器用法

启动后支持以下命令：

| 输入 | 功能 |
|------|------|
| `status` | 查看当前稳定目标、均值、标准差、偏置后抓取点 |
| `Enter` 或 `grasp` | 执行一次抓取 |
| `home` | 机械臂回零位 |
| `q` / `quit` | 退出 |

推荐顺序：

1. 把 `cube` 放到目标位置
2. 确认视觉窗口中 `Base XYZ` 稳定
3. 在抓取终端输入 `status`
4. 确认显示 `工作空间检查: 通过`
5. 再按回车执行抓取

---

## 当前抓取流程

`grasp_executor.py` 当前流程：

1. 订阅 `/target_position`
2. 在最近 `0.8s` 内累计目标样本
3. 只接受“新鲜且稳定”的目标：
   - 默认至少 `4` 个样本
   - `X/Y` 标准差不超过 `4 mm`
   - `Z` 标准差不超过 `6 mm`
4. 对目标点加抓取偏置 `GRASP_BIAS_X/Y/Z`
5. 读取当前真实末端姿态 `get_kin_data()['actual_tcp_pose']`
6. 保持当前 `rx/ry/rz` 不变，只改 `x/y/z`
7. 执行：
   - 打开夹爪
   - `movej` 到接近点
   - `movel` 直线下压
   - 闭合夹爪
   - `movel` 提升

这套流程适合当前阶段的“顶部下压抓取”。

---

## 关键参数

文件：[grasp_executor.py](~/lebai-shaft-inspection/gemini_depth_ws/grasp_executor.py)

当前最重要的参数如下：

| 参数 | 当前作用 |
|------|-----------|
| `APPROACH_HEIGHT` | 接近点高于抓取点的距离 |
| `LIFT_HEIGHT` | 抓取后抬升高度 |
| `GRASP_BIAS_X` | 左右补偿 |
| `GRASP_BIAS_Y` | 前后补偿 |
| `GRASP_BIAS_Z` | 高低补偿 |
| `MOVEL_SPEED` | 直线下压速度 |
| `MOVEJ_SPEED` | 接近点关节运动速度 |
| `CLAW_CLOSE_FORCE` | 夹爪闭合力度 |

---

## 偏置怎么调

你现场已经确认：

- `x` 是左右
- `y` 是前后

所以调参规则如下。

### 1. 左右抓偏

调 `GRASP_BIAS_X`

- 偏左：增大或减小 `GRASP_BIAS_X`，每次建议 `5 mm`
- 偏右：反向调整

示例：

```python
GRASP_BIAS_X = -0.005
```

### 2. 前后抓偏

调 `GRASP_BIAS_Y`

- 抓到物体后面：调 `GRASP_BIAS_Y`
- 抓到物体前面：反向调 `GRASP_BIAS_Y`

示例：

```python
GRASP_BIAS_Y = 0.005
```

### 3. 下压过深或过浅

调 `GRASP_BIAS_Z`

- 压得太深：增大 `GRASP_BIAS_Z`
- 抓得太高碰不到：减小 `GRASP_BIAS_Z`

示例：

```python
GRASP_BIAS_Z = 0.020
```

建议：
- 一次只调一个轴
- 每次改 `5 mm`
- 用 `status` 先看偏置后的抓取点，再执行

---

## 当前手眼标定理解

当前默认手眼标定结果路径：

```text
~/lebai-shaft-inspection/calibration/biaoding3/result.yaml
```

这份结果对应当前真实安装状态。  
即使相机安装方向接近反装，只要标定就是在这个安装状态下做出来的，视觉到基座坐标就仍然应当信任这份矩阵。

结论：
- 不要再手工翻转坐标轴
- 不要额外补 180 度旋转
- 抓取阶段只调 `bias_x / bias_y / bias_z`

---

## 常见问题

### 1. 画面里没有 `Cam XYZ` / `Base XYZ`

看状态栏：

- `depth: NO DATA`
  说明深度话题没进来
- `info: NO INFO`
  说明相机内参没进来
- `base: WAIT ROBOT`
  说明机械臂 TCP 还没接上

只有 `depth`、`info`、`base` 都正常，坐标才会显示。

### 2. `status` 里显示“目标不可抓取”

常见原因：

- 目标坐标过期
- 最近样本数不足
- 目标点抖动太大
- 偏置后抓取点超出工作空间

先保持方块不动，等视觉框和 `Base XYZ` 稳定后再试。

### 3. 报错 `Faild(MotorMode)`

这通常表示机械臂当前不在可运动模式，常见原因：

- 处于示教模式
- 电机未真正上使能
- 控制器状态未切回运动模式

处理建议：

```bash
# 退出示教模式
python3 ~/lebai_ws/src/arm_inspection_control/arm_inspection_control/end_teach_mode.py
```

必要时重新启动机械臂控制状态：

```bash
python3 ~/lebai_ws/src/arm_inspection_control/arm_inspection_control/start.py
```

然后重新运行 `grasp_executor.py`。

### 4. 报错 `Faild(KdlErr("kinematics_inverse", -1))`

这表示目标位姿没有逆解，常见原因：

- 当前末端姿态不适合这个抓取点
- 抓取点高度太低或太高
- 偏置过大，导致目标超出当前姿态下的可达范围

优先处理顺序：

1. 先调小偏置，尤其是 `GRASP_BIAS_Z`
2. 再检查 `GRASP_BIAS_Y` 是否把目标推得过前或过后
3. 如果经常发生，说明“保持当前姿态抓取”不够稳，后续应改成固定抓取姿态方案

### 5. 抓取点在椅子上，为什么更容易失败

因为椅子位置通常比桌面更偏，更容易出现：

- 工作空间边界问题
- 当前姿态下 IK 无解
- 夹爪与椅背/椅面干涉风险

建议：

- 先把目标放在更容易到达的位置调通
- 等偏置和姿态稳定后，再逐渐往椅子位置扩展

---

## 推荐调试流程

### 第一步：只看视觉

确保：

- `cube` 识别稳定
- `Cam XYZ` 稳定
- `Base XYZ` 稳定

### 第二步：只看执行器状态

运行：

```bash
python3 grasp_executor.py
```

然后输入：

```text
status
```

观察：

- 样本数是否足够
- 抓取点是否在工作空间内
- 偏置是否合理

### 第三步：小步调偏置

每次只调一个轴，每次 `5 mm`。

### 第四步：人工监督抓取

第一次抓取必须站在机械臂旁边，随时准备停止。

---

## 当前建议

当前最适合你的路线仍然是：

1. `yolo_detector_stage2` 负责稳定发布 `/target_position`
2. `grasp_executor.py` 手动触发抓取
3. 通过 `GRASP_BIAS_X/Y/Z` 做现场补偿
4. 等偏置收敛后，再考虑自动抓取或放置流程

这条链路最短，也最适合当前正在联调的阶段。
