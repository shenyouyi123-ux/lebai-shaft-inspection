#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
离线手眼标定脚本（自动适配 m/mm + rad/deg）
"""

import os
import cv2
import numpy as np
import pandas as pd
from tqdm import tqdm
import yaml
from transforms3d.euler import euler2mat, mat2euler

# ==================== 参数 ====================
PHOTO_DIR   = "./photos"
EXCEL_FILE  = "position.xlsx"
SQUARE_SIZE = 20.0                # mm
PATTERN_SIZE = (6, 9)
START_ROW   = 1                   # 有表头=1，无表头=0
# ============================================

# 检查文件
if not os.path.exists(PHOTO_DIR):
    print(f"错误: 照片文件夹 '{PHOTO_DIR}' 不存在！")
    exit(1)

if not os.path.exists(EXCEL_FILE):
    print(f"错误: Excel文件 '{EXCEL_FILE}' 不存在！")
    exit(1)

# ==================== 读取Excel ====================
print("正在读取 position.xlsx ...")
df = pd.read_excel(EXCEL_FILE, header=None)
coords_list = df.iloc[START_ROW:].values.tolist()

print(f"读取到 {len(coords_list)} 组坐标")
print("前5行数据：")
for row in coords_list[:5]:
    print(row)

# ==================== 读取图片 ====================
photo_files = []
for f in os.listdir(PHOTO_DIR):
    if f.lower().endswith(('.jpg', '.png', '.jpeg')):
        try:
            num = int(''.join(filter(str.isdigit, f)))
        except:
            num = 999
        photo_files.append((num, f))

photo_files.sort()
photo_files = [f[1] for f in photo_files]

print(f"检测到 {len(photo_files)} 张图片")

# 对齐数量
min_len = min(len(photo_files), len(coords_list))
photo_files = photo_files[:min_len]
coords_list = coords_list[:min_len]

# ==================== 数据准备 ====================
objpoints = []
imgpoints = []
T_base_ends = []

objp = np.zeros((PATTERN_SIZE[0]*PATTERN_SIZE[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:PATTERN_SIZE[0], 0:PATTERN_SIZE[1]].T.reshape(-1,2) * SQUARE_SIZE

detected_dir = "./detected"
os.makedirs(detected_dir, exist_ok=True)

valid_count = 0
unit_checked = False
angle_checked = False
use_meter = False
use_degree = False

print("\n开始检测角点...")

for i, (photo, coord) in enumerate(tqdm(zip(photo_files, coords_list), total=min_len)):
    img = cv2.imread(os.path.join(PHOTO_DIR, photo))
    if img is None:
        continue

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    ret, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE)

    if not ret:
        print(f"未检测到角点: {photo}")
        continue

    corners2 = cv2.cornerSubPix(
        gray, corners, (11,11), (-1,-1),
        (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,30,0.001)
    )

    objpoints.append(objp)
    imgpoints.append(corners2)

    # ===== 坐标处理 =====
    x, y, z, rx, ry, rz = map(float, coord[:6])

    # ---------- 平移单位判断 ----------
    if not unit_checked:
        if abs(x) < 10:
            print("\n检测到平移单位为【米(m)】，自动转换为 mm")
            use_meter = True
        else:
            print("\n检测到平移单位为【毫米(mm)】")
        unit_checked = True

    if use_meter:
        pos = np.array([x, y, z]) * 1000.0
    else:
        pos = np.array([x, y, z])

    # ---------- 角度单位判断 ----------
    if not angle_checked:
        # 超过2π基本就是度
        if abs(rx) > 6 or abs(ry) > 6 or abs(rz) > 6:
            print("检测到角度单位为【度(deg)】，自动转换为 rad")
            use_degree = True
        else:
            print("检测到角度单位为【弧度(rad)】")
        angle_checked = True

    if use_degree:
        R = euler2mat(np.deg2rad(rx), np.deg2rad(ry), np.deg2rad(rz), 'sxyz')
    else:
        R = euler2mat(rx, ry, rz, 'sxyz')

    # 构造齐次矩阵
    T = np.eye(4)
    T[:3,:3] = R
    T[:3,3] = pos
    T_base_ends.append(T)

    valid_count += 1

    cv2.drawChessboardCorners(img, PATTERN_SIZE, corners2, ret)
    cv2.imwrite(os.path.join(detected_dir, f"d_{photo}"), img)

print(f"\n有效样本: {valid_count}")

if valid_count < 12:
    print("样本不足（至少12张）！")
    exit(1)

# ==================== 相机标定 ====================
ret, K, dist, rvecs, tvecs = cv2.calibrateCamera(
    objpoints, imgpoints, gray.shape[::-1], None, None
)

print(f"\n重投影误差: {ret:.4f}")

# ==================== 手眼标定 ====================
R_gripper2base = [T[:3,:3] for T in T_base_ends]
t_gripper2base = [T[:3,3] for T in T_base_ends]

R_target2cam = []
t_target2cam = []

for rvec, tvec in zip(rvecs, tvecs):
    R,_ = cv2.Rodrigues(rvec)
    R_target2cam.append(R)
    t_target2cam.append(tvec.squeeze())

R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
    R_gripper2base, t_gripper2base,
    R_target2cam, t_target2cam,
    method=cv2.CALIB_HAND_EYE_TSAI
)

T_cam2hand = np.eye(4)
T_cam2hand[:3,:3] = R_cam2gripper
T_cam2hand[:3,3] = t_cam2gripper.squeeze()

# ==================== 输出 ====================
print("\n=== 标定结果 ===")
print(np.round(T_cam2hand,4))

euler = np.rad2deg(mat2euler(R_cam2gripper))
t = t_cam2gripper.flatten()

print("\n平移(mm):", np.round(t,3))
print("旋转(deg):", np.round(euler,3))

# ==================== 保存 ====================
result = {
    "matrix": T_cam2hand.tolist(),
    "translation_mm": t.tolist(),
    "rotation_deg": euler.tolist(),
    "K": K.tolist(),
    "dist": dist.tolist(),
    "reprojection_error": float(ret),
    "samples": valid_count
}

with open("result.yaml","w") as f:
    yaml.safe_dump(result, f)

np.save("T.npy", T_cam2hand)

print("\n结果已保存（result.yaml / T.npy）")