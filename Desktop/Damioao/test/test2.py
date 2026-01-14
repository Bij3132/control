import serial
import time
import math
from DM_CAN import *

def normalize_angle_deg(angle_deg):
    """
    Normalize any angle to [0, 360) degrees.
    """
    return angle_deg % 360

# -----------------------------
# Serial Port
# -----------------------------
ser = serial.Serial("COM9", 921600, timeout=0.5)

Motor1 = Motor(DM_Motor_Type.DM4310, SlaveID=0x01, MasterID=0x11)
MotorCtrl = MotorControl(ser)
MotorCtrl.addMotor(Motor1)

MotorCtrl.enable(Motor1)
print("Motor enabled")

dt = 0.01
print_interval = 2.0

next_loop_time = time.perf_counter() + dt
next_print_time = time.perf_counter() + print_interval

try:
    while True:
        # Send small velocity command
        MotorCtrl.control_Vel(Motor1, 0.5)

        # Read feedback
        MotorCtrl.recv()

        if time.perf_counter() >= next_print_time:

            # -------------------------
            # 1. Get RAW encoder (radians)
            # -------------------------
            raw_rad = Motor1.getPosition()

            # -------------------------
            # 2. Convert rad → degrees
            # -------------------------
            deg = math.degrees(raw_rad)

            # -------------------------
            # 3. Normalize to 0–360
            # -------------------------
            norm_deg = normalize_angle_deg(deg)

            print(f"Raw(rad): {raw_rad:.3f} | Deg: {deg:.2f}° | Normalized: {norm_deg:.2f}°")

            next_print_time += print_interval

        # keep fixed update time
        sleep_time = next_loop_time - time.perf_counter()
        if sleep_time > 0:
            time.sleep(sleep_time)
        next_loop_time += dt

except KeyboardInterrupt:
    pass

finally:
    MotorCtrl.disable(Motor1)
    ser.close()
    print("Motor disabled, serial closed")