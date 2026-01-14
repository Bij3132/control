import serial
import time
from DM_CAN2 import *
import math

# -----------------------------
# 1. Configure Serial Port (Linux ACM)
# -----------------------------
acm_port = 'COM9'  # <-- Replace with your actual ACM port
baud_rate = 921600
timeout = 0.5  # seconds

try:
    ser = serial.Serial(port=acm_port, baudrate=baud_rate, timeout=timeout)
    if ser.is_open:
        print(f"✔ Serial port {acm_port} opened successfully")
    else:
        ser.open()
        print(f"✔ Serial port {acm_port} opened")
except Exception as e:
    print(f"❌ Failed to open serial port {acm_port}: {e}")
    exit(1)

# -----------------------------
# 2. Initialize Motors
# -----------------------------
# Use correct SlaveID / MasterID pairs
Motor1 = Motor(DM_Motor_Type.DM4310, SlaveID=0x01, MasterID=0x11)
Motor2 = Motor(DM_Motor_Type.DM4310, SlaveID=0x02, MasterID=0x12)

MotorCtrl = MotorControl(ser, debug=True)  # debug=True prints command/feedback info
MotorCtrl.addMotor(Motor1)
MotorCtrl.addMotor(Motor2)

# -----------------------------
# 3. Enable Motors (with delay)
# -----------------------------
MotorCtrl.enable(Motor1)
time.sleep(0.05)
MotorCtrl.enable(Motor2)
time.sleep(0.05)
print("Motors enabled")

# -----------------------------
# 4. Control Loop Example
# -----------------------------
try:
    for i in range(1000):
        t = time.time()
        q = math.sin(t)

        # Motor1: control velocity
        MotorCtrl.control_Vel(Motor1, 5 * q)

        # Motor2: control velocity
        MotorCtrl.control_Vel(Motor2, 5 * q)

        # Receive feedback from motors
        MotorCtrl.recv()

        # Print positions for debug
        print(f"Motor1 POS: {Motor1.getPosition():.2f}, Motor2 POS: {Motor2.getPosition():.2f}")

        time.sleep(0.01)  # 10 ms loop

except KeyboardInterrupt:
    print("Stopping motor control loop")

# -----------------------------
# 5. Disable Motors (with delay)
# -----------------------------
MotorCtrl.disable(Motor1)
time.sleep(0.05)
MotorCtrl.disable(Motor2)
time.sleep(0.05)
# time.sleep(0.05)
ser.close()
print("Motors disabled, serial port closed")