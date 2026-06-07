"""
通用拍照脚本
用途: 从摄像头拍照保存
输出: 论文图5.1(平台全景), 图5.9(温度计特写)

操作:
  c - 拍照保存
  q - 退出

用法:
  python capture_photo.py                          # 默认保存为 captured_photo.png
  python capture_photo.py --output platform.png    # 指定输出文件名
"""
import cv2
import sys
import argparse

def main():
    parser = argparse.ArgumentParser(description="摄像头拍照工具")
    parser.add_argument("--output", "-o", default="captured_photo.png",
                        help="输出文件名 (默认: captured_photo.png)")
    parser.add_argument("--camera", "-c", type=int, default=0,
                        help="摄像头编号 (默认: 0)")
    args = parser.parse_args()

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print("错误: 无法打开摄像头")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)

    print(f"拍照模式已启动 (输出: {args.output})")
    print("按 'c' 拍照保存, 按 'q' 退出")

    photo_count = 0
    while True:
        ret, frame = cap.read()
        if not ret:
            print("无法读取帧")
            break

        display = frame.copy()
        cv2.putText(display, "Press 'c' to capture, 'q' to quit", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.imshow("Capture", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('c'):
            if photo_count == 0:
                filename = args.output
            else:
                name, ext = args.output.rsplit('.', 1)
                filename = f"{name}_{photo_count}.{ext}"
            cv2.imwrite(filename, frame)
            print(f"照片已保存: {filename}")
            photo_count += 1

    cap.release()
    cv2.destroyAllWindows()
    print(f"共拍摄 {photo_count} 张照片")

if __name__ == "__main__":
    main()
