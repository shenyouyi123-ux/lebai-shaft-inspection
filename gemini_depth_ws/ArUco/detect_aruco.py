"""
ArUco 实时检测脚本
用途: 检测摄像头画面中的 ArUco 标签，标注ID和坐标轴
输出: 论文图5.2 - ArUco检测截图

操作:
  s - 保存当前帧为截图
  q - 退出
"""
import cv2
import numpy as np
import sys

def main():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("错误: 无法打开摄像头，请检查设备连接")
        print("尝试: ls /dev/video*")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    parameters = cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)

    # 相机内参 (需根据实际相机标定结果修改)
    # 以下为 640x480 的近似值，实际使用请替换
    camera_matrix = np.array([
        [800, 0, 640],
        [0, 800, 360],
        [0, 0, 1]
    ], dtype=np.float64)
    dist_coeffs = np.zeros(5)

    marker_length = 0.05  # 标签实际边长 50mm = 0.05m

    print("ArUco 检测已启动")
    print("按 's' 保存截图, 按 'q' 退出")

    frame_count = 0
    while True:
        ret, frame = cap.read()
        if not ret:
            print("无法读取帧")
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected = detector.detectMarkers(gray)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for i in range(len(ids)):
                rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(
                    corners[i], marker_length, camera_matrix, dist_coeffs
                )
                cv2.drawFrameAxes(frame, camera_matrix, dist_coeffs,
                                  rvec[0], tvec[0], marker_length * 0.5)

            status_text = f"Detected: {len(ids)} markers | IDs: {ids.flatten().tolist()}"
        else:
            status_text = "No markers detected"

        cv2.putText(frame, status_text, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.imshow("ArUco Detection", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            filename = "aruco_detection_result.png"
            cv2.imwrite(filename, frame)
            print(f"截图已保存: {filename}")

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
