
from robot_hat import Servo
from robot_hat.utils import reset_mcu
import time
reset_mcu(); time.sleep(0.2)
s = Servo('P0')
for a in (-90, -45, 0, 45, 90, 0, -90):
    print(a); s.angle(a); time.sleep(1.5)
s.pulse_width_percent(0)