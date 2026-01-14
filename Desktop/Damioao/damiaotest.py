import math
from DM_CAN import *
import serial
import serial.tools.list_ports
import time

# === Auto-detect USB-CAN adapter on Raspberry Pi (ACM only) ===
ports = serial.tools.list_ports.comports()
damiao_ports = [p.device for p in ports if 'COM' in p.device]  # Only /dev/ttyACM*

if not damiao_ports:
    print("No DaMiao USB-CAN adapter found on COM port!")
    print("Available ports:", [p.device for p in ports])
    exit(1)

serial_port = damiao_ports[0]
print(f"Using Raspberry Pi ACM port: {serial_port}")
serial_device = serial.Serial(serial_port, 921600, timeout=0.5)

# === Setup Motors ===
Motor1 = Motor(DM_Motor_Type.DM6006, 0x01, 0x11)
Motor2 = Motor(DM_Motor_Type.DM6006, 0x02, 0x12)

MotorControl1 = MotorControl(serial_device)
MotorControl1.addMotor(Motor1)
MotorControl1.addMotor(Motor2)

# === Switch to Velocity Mode & Enable Both ===
MotorControl1.switchControlMode(Motor1, Control_Type.VEL)
MotorControl1.switchControlMode(Motor2, Control_Type.VEL)
MotorControl1.enable(Motor1)
MotorControl1.enable(Motor2)

print("Starting synchronized motion sequence...")

# === 4. Go to 0 position (POS_VEL mode) ===
print("Both motors: Going to 0 rad...")
MotorControl1.switchControlMode(Motor1, Control_Type.POS_VEL)
MotorControl1.switchControlMode(Motor2, Control_Type.POS_VEL)
MotorControl1.control_Pos_Vel(Motor1, 0.0, 1.0)
MotorControl1.control_Pos_Vel(Motor2, 0.0, 1.0)
time.sleep(3)

# === 1. Forward 3 rad/s for 5 seconds ===
print("Both motors: Forward 3 rad/s...")
for _ in range(5000):
    MotorControl1.control_Vel(Motor1, 5.0)
    MotorControl1.control_Vel(Motor2, -5.0)
    time.sleep(0.001)

# === 2. Backward 3 rad/s for 5 seconds ===
print("Both motors: Backward 3 rad/s...")
for _ in range(5000):
    MotorControl1.control_Vel(Motor1, -3.0)
    MotorControl1.control_Vel(Motor2, -3.0)
    time.sleep(0.001)

# === 3. Emergency Brake ===
print("Emergency brake!")
for _ in range(100):
    MotorControl1.control_Vel(Motor1, 0.0)
    MotorControl1.control_Vel(Motor2, 0.0)
    time.sleep(0.001)

# === 4. Go to 0 position (POS_VEL mode) ===
print("Both motors: Going to 0 rad...")
MotorControl1.switchControlMode(Motor1, Control_Type.POS_VEL)
MotorControl1.switchControlMode(Motor2, Control_Type.POS_VEL)
MotorControl1.control_Pos_Vel(Motor1, 0.0, 3.0)
MotorControl1.control_Pos_Vel(Motor2, 0.0, 3.0)
time.sleep(3)

# === 5. Go to 60 rad at 3 rad/s ===
print("Both motors: Going to 60 rad...")
MotorControl1.control_Pos_Vel(Motor1, 0.9076, 3.0)
MotorControl1.control_Pos_Vel(Motor2, 0.9076, 3.0)
time.sleep(4)

# === 6. Return to 0 rad ===
print("Both motors: Returning to 0 rad...")
MotorControl1.control_Pos_Vel(Motor1, 0.0, 3.0)
MotorControl1.control_Pos_Vel(Motor2, 0.0, 3.0)
time.sleep(4)

# === Done ===
print("Sequence complete. Disabling both motors.")
MotorControl1.disable(Motor1)
MotorControl1.disable(Motor2)
serial_device.close()