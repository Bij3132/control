import serial
import time
import math
from DM_CAN import *

def normalize_angle_deg(angle_deg):
    return angle_deg % 360

# -----------------------------
# Serial Port
# -----------------------------
ser = serial.Serial("COM9", 921600, timeout=0.5)

Motor1 = Motor(DM_Motor_Type.DM4310, SlaveID=0x01, MasterID=0x11)
MotorCtrl = MotorControl(ser)
MotorCtrl.addMotor(Motor1)

# -----------------------------------------
# IMPORTANT: Disable torque so motor is free
# -----------------------------------------
MotorCtrl.disable(Motor1)
print("Torque disabled. Rotate motor by hand.")

time.sleep(0.5)

# Still need to read encoder → so re-enter communication mode
MotorCtrl.enable_feedback(Motor1)  # ⭐ if your library supports this
# if not, just leave motor disabled and only call recv()

print_interval = 2.0
next_print = time.perf_counter() + print_interval

try:
    while True:

        # Read feedback (no torque applied)
        MotorCtrl.recv()

        if time.perf_counter() >= next_print:

            # raw radians
            raw_rad = Motor1.getPosition()

            # convert rad → degree
            deg = math.degrees(raw_rad)

            # normalize 0–360
            norm_deg = normalize_angle_deg(deg)

            print(f"Raw(rad): {raw_rad:.3f}  | Degrees: {deg:.2f}°  | Normalized: {norm_deg:.2f}°")

            next_print += print_interval

        time.sleep(0.01)

except KeyboardInterrupt:
    print("Stopping...")

finally:
    MotorCtrl.disable(Motor1)
    ser.close()
    print("Motor disabled, serial closed")
