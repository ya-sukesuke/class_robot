from robot_hat import Servo
from robot_hat.utils import reset_mcu
import time

# ===== 初期化 =====
reset_mcu()
time.sleep(0.2)

servo = Servo("P0")   # サーボをつないだピン
servo.angle(0)        # スタート位置（腕が直立）

if __name__ == "__main__":
    print("s + Enter で回転、Ctrl+C で終了")
    try:
        while True:
            if input("> ") == "s":
                servo.angle(0)
                time.sleep(0.5)
                for a in range(0, 91, 10):        # 0〜90° だけ動かす（腕が直立〜下ろす）
                    servo.angle(a)
                    print(a)
                    time.sleep(0.1)
    except KeyboardInterrupt:
        print("終了")
    finally:
        # PWM はロボットHAT が出し続けるので、信号を止めないと終了後も力が入ったままになる
        servo.angle(0)
        time.sleep(0.5)
        servo.pulse_width_percent(0)
