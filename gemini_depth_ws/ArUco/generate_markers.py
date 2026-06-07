"""
生成4张ArUco标签图片 (DICT_4X4_50, ID 0-3)
打印尺寸建议: 50mm x 50mm
"""
import cv2
import numpy as np
import os

output_dir = os.path.dirname(os.path.abspath(__file__))
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

marker_size = 200  # pixels (打印时缩放到50mm即可)
border_bits = 1

for marker_id in range(4):
    marker_img = cv2.aruco.generateImageMarker(aruco_dict, marker_id, marker_size)
    bordered = cv2.copyMakeBorder(marker_img, 30, 30, 30, 30, cv2.BORDER_CONSTANT, value=255)
    filename = os.path.join(output_dir, f"aruco_4x4_id{marker_id}.png")
    success, buf = cv2.imencode('.png', bordered)
    with open(filename, 'wb') as f:
        f.write(buf.tobytes())
    print(f"Generated: {filename}")

print("\nDone! 4 markers generated (DICT_4X4_50, ID 0-3)")
print("打印建议: 每张标签打印为 50mm x 50mm")
