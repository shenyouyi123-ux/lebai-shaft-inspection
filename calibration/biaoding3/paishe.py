#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RealSense D435 拍照工具 - 终端控制版（窗口失去焦点也能用）
"""

import pyrealsense2 as rs
import numpy as np
import cv2
import os
import time
import threading
import sys
import select
import termios
import tty
from datetime import datetime

# ==================== 配置参数 ====================
SAVE_DIR = "photos"
COLOR_WIDTH, COLOR_HEIGHT = 640, 480
FPS = 30
JPG_QUALITY = 95
# =================================================

os.makedirs(SAVE_DIR, exist_ok=True)

# 全局变量
pipeline = None
profile = None
is_running = True
count = 0
key_pressed = None

class KeyboardThread(threading.Thread):
    """独立的键盘监听线程"""
    def __init__(self):
        super().__init__()
        self.daemon = True
        self.key = None
        self.settings = termios.tcgetattr(sys.stdin)
        
    def run(self):
        print("键盘监听已启动，按 'p' 拍照，'q' 退出，'s' 保存并继续...")
        while is_running:
            try:
                if select.select([sys.stdin], [], [], 0.1)[0]:
                    self.key = sys.stdin.read(1).lower()
                    if self.key:
                        print(f"检测到按键: {self.key}")
            except:
                pass
                
    def get_key(self):
        key = self.key
        self.key = None
        return key
    
    def restore_terminal(self):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

def init_camera():
    """初始化相机"""
    global pipeline, profile
    
    try:
        ctx = rs.context()
        devices = ctx.query_devices()
        if len(devices) == 0:
            print("未检测到 RealSense 设备！")
            return False
        print(f"检测到设备: {devices[0].get_info(rs.camera_info.name)}")
    except Exception as e:
        print(f"设备检测失败: {e}")
        return False
    
    pipeline = rs.pipeline()
    config = rs.config()
    
    try:
        # 启用彩色流
        config.enable_stream(rs.stream.color, COLOR_WIDTH, COLOR_HEIGHT, rs.format.bgr8, FPS)
        
        print(f"启动分辨率: {COLOR_WIDTH}x{COLOR_HEIGHT} @ {FPS}fps")
        profile = pipeline.start(config)
        
        # 获取传感器并设置参数
        sensor = profile.get_device().first_color_sensor()
        
        if sensor.supports(rs.option.enable_auto_exposure):
            sensor.set_option(rs.option.enable_auto_exposure, 0)
            sensor.set_option(rs.option.exposure, 100)
            
        if sensor.supports(rs.option.enable_auto_white_balance):
            sensor.set_option(rs.option.enable_auto_white_balance, 0)
            
        print("RealSense 初始化成功！")
        return True
        
    except Exception as e:
        print(f"配置失败: {e}")
        try:
            # 尝试更低分辨率
            config = rs.config()
            config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
            profile = pipeline.start(config)
            print("使用 640x480 @ 30fps 成功！")
            return True
        except Exception as e2:
            print(f"所有配置都失败: {e2}")
            return False

def get_frame_safe():
    """安全获取帧"""
    try:
        frames = pipeline.wait_for_frames(timeout_ms=2000)
        color_frame = frames.get_color_frame()
        if not color_frame:
            return None
        return np.asanyarray(color_frame.get_data())
    except Exception as e:
        print(f"取帧异常：{e}")
        return None

def capture_photo():
    """拍照功能"""
    global count
    photo = get_frame_safe()
    if photo is not None:
        # 生成文件名 - 使用纯数字命名：01, 02, 03... 10, 11, 12...
        # 格式：两位数命名，如 01.jpg, 02.jpg, ..., 10.jpg, 11.jpg
        filename = f"{count+1:02d}.jpg"
        path = os.path.join(SAVE_DIR, filename)
        
        # 保存照片
        cv2.imwrite(path, photo, [int(cv2.IMWRITE_JPEG_QUALITY), JPG_QUALITY])
        
        print(f"✓ 第 {count+1:02d} 张已保存 → {filename}")
        count += 1
        
        # 显示保存成功的提示
        flash = photo.copy()
        flash = cv2.addWeighted(flash, 0.3, np.ones_like(flash) * 255, 0.7, 0)
        cv2.putText(flash, "CAPTURED!", (100, 300),
                   cv2.FONT_HERSHEY_SIMPLEX, 2, (0, 255, 0), 6)
        cv2.putText(flash, f"No.{count:02d}", (250, 400),
                   cv2.FONT_HERSHEY_SIMPLEX, 2, (255, 255, 0), 4)
        cv2.imshow("D435 - 实时预览", flash)
        cv2.waitKey(300)
        return True
    else:
        print("✗ 拍照失败，无法获取帧")
        return False

def continuous_capture():
    """连续拍照模式"""
    global count
    print("\n进入连续拍照模式...")
    print("按 'p' 单张拍照，'s' 开始/停止连拍，'q' 退出")
    
    continuous_mode = False
    last_capture_time = 0
    capture_interval = 1.0  # 连拍间隔（秒）
    
    while is_running:
        # 获取键盘输入
        key = keyboard_thread.get_key()
        
        if key == 'q':
            print("退出连续拍照模式")
            break
        elif key == 'p':
            capture_photo()
        elif key == 's':
            continuous_mode = not continuous_mode
            status = "开始" if continuous_mode else "停止"
            print(f"{status}连续拍照...")
        
        # 连拍逻辑
        if continuous_mode:
            current_time = time.time()
            if current_time - last_capture_time >= capture_interval:
                if capture_photo():
                    last_capture_time = current_time
        
        # 获取并显示帧
        frame = get_frame_safe()
        if frame is not None:
            # 添加UI信息
            display = frame.copy()
            status_text = "连续拍照中..." if continuous_mode else "等待指令"
            
            cv2.putText(display, f"已拍: {count:02d}", (10, 40),
                       cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            cv2.putText(display, f"状态: {status_text}", (10, 80),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
            cv2.putText(display, "P:单张 S:连拍 Q:退出", (10, 120),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
            
            cv2.imshow("D435 - 实时预览", display)
        
        # OpenCV等待（短时间）
        cv2.waitKey(50)

def start_from_existing():
    """检查已有文件，从最后一个编号开始"""
    global count
    existing_files = []
    
    for file in os.listdir(SAVE_DIR):
        if file.endswith('.jpg'):
            try:
                # 提取数字部分（去掉 .jpg 后缀）
                num_part = file[:-4]
                num = int(num_part)
                existing_files.append(num)
            except ValueError:
                continue
    
    if existing_files:
        max_num = max(existing_files)
        count = max_num
        print(f"检测到已有 {max_num} 张照片，将从 {max_num+1:02d}.jpg 开始")
    else:
        print("未检测到已有照片，将从 01.jpg 开始")
        count = 0

# 主程序
if __name__ == "__main__":
    print("=" * 50)
    print("RealSense D435 终端控制拍照工具")
    print("照片命名格式：01.jpg, 02.jpg, 03.jpg...")
    print("=" * 50)
    
    # 检查已有文件，确定起始编号
    start_from_existing()
    
    # 初始化相机
    print("\n正在初始化相机...")
    if not init_camera():
        print("相机初始化失败！")
        sys.exit(1)
    
    # 设置终端为非阻塞模式
    tty.setcbreak(sys.stdin.fileno())
    
    # 启动键盘监听线程
    keyboard_thread = KeyboardThread()
    keyboard_thread.start()
    
    # 创建显示窗口
    cv2.namedWindow("D435 - 实时预览", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("D435 - 实时预览", 800, 600)
    
    print("\n" + "=" * 50)
    print("操作说明：")
    print("  按 'p' - 拍摄单张照片 (保存为 01.jpg, 02.jpg...)")
    print("  按 'c' - 进入连续拍照模式")
    print("  按 'q' - 退出程序")
    print("  在终端输入命令（即使窗口失去焦点）")
    print("=" * 50 + "\n")
    
    try:
        # 主循环
        last_frame_time = time.time()
        frame_count = 0
        fps = 0
        
        while is_running:
            # 获取键盘输入
            key = keyboard_thread.get_key()
            
            if key == 'q':
                print("收到退出指令...")
                break
            elif key == 'p':
                capture_photo()
            elif key == 'c':
                continuous_capture()
            
            # 获取并显示帧
            frame = get_frame_safe()
            if frame is not None:
                # 计算FPS
                frame_count += 1
                current_time = time.time()
                if current_time - last_frame_time >= 1.0:
                    fps = frame_count
                    frame_count = 0
                    last_frame_time = current_time
                
                # 显示帧
                display = frame.copy()
                cv2.putText(display, f"FPS: {fps:2d}", (10, 40),
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
                cv2.putText(display, f"下一张: {count+1:02d}.jpg", (10, 80),
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 0), 2)
                cv2.putText(display, "P:拍照 C:连拍 Q:退出", (10, 120),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2)
                
                cv2.imshow("D435 - 实时预览", display)
            
            # 短时间等待（避免占用太多CPU）
            cv2.waitKey(30)
            
    except KeyboardInterrupt:
        print("\n程序被中断")
    except Exception as e:
        print(f"程序异常: {e}")
    finally:
        # 清理
        is_running = False
        if pipeline:
            pipeline.stop()
        cv2.destroyAllWindows()
        keyboard_thread.restore_terminal()
        
        print(f"\n程序结束")
        print(f"共拍摄 {count} 张照片")
        print(f"保存路径: {os.path.abspath(SAVE_DIR)}")
        print(f"照片命名: 01.jpg 到 {count:02d}.jpg")