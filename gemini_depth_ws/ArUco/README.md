# ArUco 视觉识别 - Ubuntu 操作指南

本文件夹包含毕业论文实验所需的 ArUco 标签和检测脚本。
将整个 `aruco` 文件夹复制到 Ubuntu 机器后，按以下步骤执行。

---

## 环境准备

```bash
# 安装依赖
pip install opencv-python opencv-contrib-python numpy

# 如果需要使用摄像头
sudo apt install v4l-utils
# 检查摄像头设备
v4l2-ctl --list-devices
```

---

## 步骤1: ArUco 标签检测 (论文图5.2)

启动摄像头，实时检测画面中的 ArUco 标签，标注ID和坐标轴。

```bash
cd aruco
python detect_aruco.py
```

- 按 `s` 键保存截图到 `aruco_detection_result.png`
- 按 `q` 键退出

---

## 步骤2: YOLO 方块/支架检测 (论文图5.3)

```bash
# 假设 yolo_detector_stage2 脚本在上级目录或指定路径
python yolo_detector_stage2.py --source 0
```

- 按 `s` 键保存截图
- 按 `q` 键退出

---

## 步骤3: 拍摄数显温度计照片 (论文图5.9)

```bash
python capture_photo.py
```

- 按 `c` 键拍照保存
- 按 `q` 键退出

---

## 步骤4: 拍摄实验平台整体照片 (论文图5.1)

```bash
python capture_photo.py --output platform_overview.png
```

---

## 文件清单

| 文件 | 用途 |
|------|------|
| `aruco_4x4_id0.png` ~ `id3.png` | 4张ArUco标签 (打印用, 50mm×50mm) |
| `generate_markers.py` | 标签生成脚本 (已执行完毕) |
| `detect_aruco.py` | ArUco实时检测脚本 |
| `capture_photo.py` | 通用拍照脚本 |
| `README.md` | 本文件 |

---

## 标签信息

- 字典: `DICT_4X4_50`
- ID: 0, 1, 2, 3
- 建议打印尺寸: 50mm × 50mm
- 标签实际边长(用于姿态估计): 0.05m

---

## 给AI的指令

如果你是接收此文件夹并执行任务的AI，请按以下顺序操作:

1. 确认摄像头可用 (`ls /dev/video*`)
2. 安装依赖 (`pip install opencv-python opencv-contrib-python numpy`)
3. 运行 `detect_aruco.py`，确认能检测到4个标签，保存截图
4. 运行 YOLO 检测脚本，保存截图
5. 运行 `capture_photo.py` 拍摄温度计特写和平台全景
6. 所有截图保存在当前目录下，文件名见各步骤说明
