import cv2
import numpy as np
import mediapipe as mp
import pygame
import serial
import threading
import struct
import time
import signal
import sys
import atexit

# ========== 设置 ==========
TEST_MODE = False
DEBUG_SERIAL = True
SERIAL_PORT = "/dev/myserial"
BAUDRATE = 115200
CAR_SPEED = 10

# ========== 摄像头释放清理 ==========
cap = None
def cleanup():
    global cap
    print("执行清理...")
    try:
        if cap:
            cap.release()
        cv2.destroyAllWindows()
    except Exception as e:
        print(f"[清理异常]: {e}")

atexit.register(cleanup)

# ========== 小车控制类 ==========
class SimpleRosmaster:
    def __init__(self, port='/dev/myserial', baudrate=115200, debug=False):
        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=8,
            parity='N',
            stopbits=1,
            timeout=1
        )
        self.__debug = debug
        self.__HEAD = 0xFF
        self.__DEVICE_ID = 0xFC
        self.__COMPLEMENT = 257 - self.__DEVICE_ID

        self.FUNC_CAR_RUN = 0x11

        if self.ser.is_open:
            print(f"串口 {self.ser.name} 已打开")
        else:
            print("串口未成功打开")

    def __del__(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()
            print("串口已关闭")

    def set_car_run(self, state, speed):
        try:
            t_speed = bytearray(struct.pack('h', int(speed)))
            cmd = [self.__HEAD, self.__DEVICE_ID, 0x00, self.FUNC_CAR_RUN,
                   0x01, int(state & 0xff), t_speed[0], t_speed[1]]
            cmd[2] = len(cmd) - 1
            checksum = sum(cmd, self.__COMPLEMENT) & 0xff
            cmd.append(checksum)
            self.ser.write(cmd)
            if self.__debug:
                print("小车控制命令:", cmd)
            time.sleep(0.002)
        except Exception as e:
            print(f'设置小车运动错误: {e}')

# ========== 初始化 ==========
pygame.mixer.init()
is_playing = False
last_gesture = None
running = True

def signal_handler(sig, frame):
    global running
    print("\n收到退出信号，准备关闭程序...")
    running = False
    sys.exit(0)

signal.signal(signal.SIGINT, signal_handler)
signal.signal(signal.SIGTERM, signal_handler)

# 初始化 MediaPipe
mp_hands = mp.solutions.hands
mp_drawing = mp.solutions.drawing_utils
hands = mp_hands.Hands(
    static_image_mode=False,
    max_num_hands=1,
    min_detection_confidence=0.5,
    min_tracking_confidence=0.5
)
hands._model_complexity = 0

# 摄像头初始化，添加重试机制
for i in range(10):
    cap = cv2.VideoCapture(0)
    if cap.isOpened():
        print("摄像头已成功打开")
        break
    print("摄像头打开失败，重试中...")
    time.sleep(0.5)
else:
    print("摄像头最终无法打开，程序退出")
    sys.exit(1)

cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cv2.namedWindow('Hand Tracking', cv2.WINDOW_NORMAL)

# 初始化串口小车
bot = None
if TEST_MODE:
    print("Running in TEST MODE")
else:
    try:
        bot = SimpleRosmaster(port=SERIAL_PORT, baudrate=BAUDRATE, debug=DEBUG_SERIAL)
    except Exception as e:
        print(f"串口初始化失败：{e}")

# ========== 手势识别 ==========
def recognize_gesture(landmarks):
    finger_tips = [8, 12, 16, 20]
    finger_dips = [6, 10, 14, 18]
    thumb_tip = 4
    thumb_ip = 3

    finger_folded = [landmarks[tip].y > landmarks[dip].y for tip, dip in zip(finger_tips, finger_dips)]

    thumb_touch = []
    for tip in finger_tips:
        dist = ((landmarks[thumb_tip].x - landmarks[tip].x) ** 2 +
                (landmarks[thumb_tip].y - landmarks[tip].y) ** 2) ** 0.5
        thumb_touch.append(dist < 0.05)

    if thumb_touch[0] and not any(thumb_touch[1:]):
        return "Forward"
    elif thumb_touch[1] and not any(thumb_touch[:1] + thumb_touch[2:]):
        return "Backward"
    elif thumb_touch[2] and not any(thumb_touch[:2] + thumb_touch[3:]):
        return "Left"
    elif thumb_touch[3] and not any(thumb_touch[:3]):
        return "Right"
    elif all(finger_folded):
        return "Open Palm"
    elif not any(finger_folded):
        return "Fist"
    elif not finger_folded[0] and all(finger_folded[1:]):
        index_tip = landmarks[8]
        index_mcp = landmarks[5]
        wrist = landmarks[0]

        vertical = index_tip.y - index_mcp.y
        horizontal = index_tip.x - wrist.x

        if vertical < -0.1:
            return "Pointing Down"
        elif vertical > 0.1:
            return "Pointing Up"
        elif horizontal < -0.1:
            return "Pointing Left"
        elif horizontal > 0.1:
            return "Pointing Right"
        else:
            return "Pointing"

    return "Unknown"

# ========== 音频播放 ==========
def play_sound_once(path):
    global is_playing
    is_playing = True
    try:
        pygame.mixer.music.load(path)
        pygame.mixer.music.play()
        while pygame.mixer.music.get_busy():
            time.sleep(0.1)
    except Exception as e:
        print("播放失败：", e)
    is_playing = False

# ========== 主循环 ==========
try:
    current_gesture_display = "None"

    while running and cap.isOpened():
        success, frame = cap.read()
        if not success:
            print("无法获取视频帧")
            time.sleep(0.2)
            continue

        frame = cv2.flip(frame, 1)
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = hands.process(rgb_frame)

        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                mp_drawing.draw_landmarks(
                    frame, hand_landmarks, mp_hands.HAND_CONNECTIONS)

                current_gesture = recognize_gesture(hand_landmarks.landmark)
                current_gesture_display = current_gesture

                if current_gesture == "Fist" and not is_playing and current_gesture != last_gesture:
                    print("检测到 Fist，播放 boom.mp3")
                    threading.Thread(target=play_sound_once, args=("boom.mp3",), daemon=True).start()

                elif current_gesture != "Unknown" and current_gesture != last_gesture:
                    if not TEST_MODE and bot:
                        if current_gesture == "Forward":
                            bot.set_car_run(1, CAR_SPEED)
                        elif current_gesture == "Backward":
                            bot.set_car_run(2, CAR_SPEED)
                        elif current_gesture == "Left":
                            bot.set_car_run(3, CAR_SPEED)
                        elif current_gesture == "Right":
                            bot.set_car_run(4, CAR_SPEED)
                        elif current_gesture == "Open Palm":
                            bot.set_car_run(0, 0)
                    elif DEBUG_SERIAL:
                        print(f"[DEBUG] TEST_MODE: 模拟执行 {current_gesture}")

                last_gesture = current_gesture
        else:
            current_gesture_display = "No Hand"
            last_gesture = None

        cv2.putText(frame, f'Gesture: {current_gesture_display}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)
        cv2.putText(frame, 'Press ESC to exit', (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)

        cv2.imshow('Hand Tracking', frame)
        if cv2.waitKey(5) & 0xFF == 27:
            print("检测到 ESC，准备退出程序...")
            break

except Exception as e:
    print(f"程序异常退出：{e}")

finally:
    print("开始释放资源...")
    cleanup()
    hands.close()
    if bot:
        del bot
    print("程序已安全退出")
    sys.exit(0)
