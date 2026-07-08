import time
import struct
import serial

# ´®¿ÚÅäÖÃ
SERIAL_PORT = "/dev/myserial"  # Èç¹ûÊÇWindows£¬ÇëÐ´³É "COM3"
BAUDRATE = 115200

# ¼ò»¯´®¿Ú¿ØÖÆÀà
class SimpleRosmaster:
    def __init__(self, port="/dev/myserial", baudrate=115200, debug=True):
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
            print(f"[INFO] Serial port {self.ser.name} opened")
        else:
            print("[ERROR] Serial port failed to open")

    def __del__(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()
            print("[INFO] Serial port closed")

    def set_car_run(self, state, speed):
        try:
            t_speed = bytearray(struct.pack('h', int(speed)))
            cmd = [self.__HEAD, self.__DEVICE_ID, 0x00, self.FUNC_CAR_RUN,
                   0x01, int(state & 0xFF), t_speed[0], t_speed[1]]
            cmd[2] = len(cmd) - 1
            checksum = sum(cmd, self.__COMPLEMENT) & 0xFF
            cmd.append(checksum)
            self.ser.write(cmd)
            if self.__debug:
                print(f"[DEBUG] Sent: {cmd}")
            time.sleep(0.002)
        except Exception as e:
            print(f"[ERROR] set_car_run failed: {e}")

# ========== Ö÷³ÌÐò ==========
if __name__ == "__main__":
    try:
        bot = SimpleRosmaster(port=SERIAL_PORT, baudrate=BAUDRATE, debug=True)
        
        print("[INFO] Move Forward for 2 seconds")
        bot.set_car_run(1, 50)  # 1: forward, speed: 50
        time.sleep(2)

        print("[INFO] Stop")
        bot.set_car_run(0, 0)   # 0: stop
    except Exception as e:
        print(f"[FATAL] {e}")
    finally:
        if 'bot' in locals():
            del bot

