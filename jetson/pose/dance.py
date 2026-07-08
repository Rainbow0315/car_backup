import json
import time
import serial
import struct
import os
import sys
from typing import List
import pygame

# ======= Serial Port Config ========
SERIAL_PORT = "/dev/myserial"#"COM3"
BAUDRATE = 115200

# ======= Light Control Action Data ========
LIGHT_ACTION_MAP = {
    "allOpen":    [0x00, 0x01],
    "allClose":   [0x00, 0x00],
    "leftOpen":   [0x01, 0x01],
    "leftClose":  [0x01, 0x00],
    "rightOpen":  [0x02, 0x01],
    "rightClose": [0x02, 0x00],
    "nothing":    []
}

# ======= Motion State Mapping ========
MOTION_STATE_MAP = {
    "forward": 1,
    "backward": 2,
    "left": 3,
    "right": 4,
    "turnAround": 6
}

# ======= Serial Wrapper Class ========
class SimpleRosmaster:
    def __init__(self, port="/dev/myserial", baudrate=115200, debug=False):
        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=8,
            parity='N',
            stopbits=1,
            timeout=1
        )
        self.debug = debug
        self.__HEAD = 0xFF
        self.__DEVICE_ID = 0xFC
        self.__COMPLEMENT = 257 - self.__DEVICE_ID
        self.FUNC_CAR_RUN = 0x11
        self.FUNC_LIGHT_CTRL = 0x07

        if self.ser.is_open:
            print(f"[INFO] Serial port {self.ser.name} opened.")
        else:
            print("[ERROR] Serial port failed to open.")

    def __del__(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()
            print("[INFO] Serial port closed.")

    def send_command(self, func_code: int, data: List[int]):
        try:
            cmd = [self.__HEAD, self.__DEVICE_ID, 0x00, func_code] + data
            cmd[2] = len(cmd) - 1
            checksum = (sum(cmd) + self.__COMPLEMENT) & 0xFF
            cmd.append(checksum)
            self.ser.write(bytearray(cmd))
            if self.debug:
                print(f"[DEBUG] Sent command: {cmd}")
            time.sleep(0.002)
        except Exception as e:
            print(f"[ERROR] send_command failed: {e}")

    def set_car_run(self, state: int, speed: int):
        try:
            t_speed = bytearray(struct.pack('h', int(speed)))
            data = [0x01, state & 0xFF, t_speed[0], t_speed[1]]
            self.send_command(self.FUNC_CAR_RUN, data)
        except Exception as e:
            print(f"[ERROR] set_car_run failed: {e}")

    def set_light(self, light_data: List[int]):
        try:
            if light_data:
                self.send_command(self.FUNC_LIGHT_CTRL, light_data)
        except Exception as e:
            print(f"[ERROR] set_light failed: {e}")

# ======= Load Dance JSON ========
def load_dance_script(filename='dance_script.json'):
    if not os.path.exists(filename):
        print(f"[ERROR] File {filename} not found.")
        return []
    with open(filename, 'r', encoding='utf-8') as f:
        try:
            return json.load(f)
        except json.JSONDecodeError as e:
            print(f"[ERROR] Invalid JSON: {e}")
            return []

# ======= Execute Dance Logic ========
def execute_dance_script(script, bot: SimpleRosmaster):
    for idx, step in enumerate(script):
        action_type = step.get("type")
        duration = step.get("duration", 0)

        print(f"\n[STEP {idx+1}] Action: {action_type}, Duration: {duration}ms")

        if action_type in MOTION_STATE_MAP:
            state = MOTION_STATE_MAP[action_type]
            bot.set_car_run(state, 50)
        elif action_type in LIGHT_ACTION_MAP:
            light_data = LIGHT_ACTION_MAP[action_type]
            if light_data:
                bot.set_light(light_data)
        else:
            print(f"[WARN] Unknown action '{action_type}', skipping.")
            continue

        time.sleep(duration / 1000.0)

        if action_type in MOTION_STATE_MAP:
            print("[INFO] Sending STOP command")
            bot.set_car_run(0, 0)

# ======= Play Music ========
def play_music(path="music.mp3"):
    try:
        pygame.mixer.init()
        pygame.mixer.music.load(path)
        pygame.mixer.music.play()
        print("[INFO] Playing music...")
    except Exception as e:
        print(f"[ERROR] Failed to play music: {e}")

# ======= Main Entry ========
if __name__ == "__main__":
    try:
        # 播放音乐
        play_music()

        # 加载舞步
        script = load_dance_script()
        if not script:
            print("[ERROR] No valid dance script loaded.")
            sys.exit(1)

        # 执行动作
        bot = SimpleRosmaster(port=SERIAL_PORT, baudrate=BAUDRATE, debug=True)
        execute_dance_script(script, bot)

        # 等待音乐播放完再退出（可选，根据音乐时长）
        while pygame.mixer.music.get_busy():
            time.sleep(0.5)

    except Exception as e:
        print(f"[FATAL] Unexpected error: {e}")
    finally:
        if 'bot' in locals():
            del bot
        pygame.mixer.quit()
        print("[INFO] Program exited cleanly.")
        sys.exit(0)



