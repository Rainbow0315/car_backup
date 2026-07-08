import cv2

cap = cv2.VideoCapture(0)  # 可尝试改为 1、2
if not cap.isOpened():
    print("摄像头打开失败")
    exit()

while True:
    ret, frame = cap.read()
    if not ret:
        print("无法读取视频帧")
        break

    cv2.imshow("Test Cam", frame)
    if cv2.waitKey(1) & 0xFF == 27:
        break

cap.release()
cv2.destroyAllWindows()
