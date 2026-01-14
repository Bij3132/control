import time
import serial
import serial.tools.list_ports
from DM_CAN import *

# ============================
# AUTO-DETECT COM PORT
# ============================
ports = serial.tools.list_ports.comports()
dm_ports = [p.device for p in ports if "COM" in p.device]

if not dm_ports:
    print("No USB–CAN adapter found!")
    exit()

serial_port = dm_ports[0]
print(f"Using COM port: {serial_port}")

ser = serial.Serial(serial_port, 921600, timeout=0.5)
print("Serial opened")

# ============================
# MOTOR SETUP
# ============================
# Use MasterID=0 to avoid mapping issues
Motor1 = Motor(DM_Motor_Type.DM6006, 0x01, 0)
Motor2 = Motor(DM_Motor_Type.DM6006, 0x02, 0)

Control = MotorControl(ser)

# Add motors individually
Control.addMotor(Motor1)
time.sleep(0.05)
Control.addMotor(Motor2)
time.sleep(0.05)

# ============================
# SWITCH TO POS_VEL MODE INDIVIDUALLY
# ============================
print("Switching Motor1 to POS_VEL Mode...")
Control.switchControlMode(Motor1, Control_Type.POS_VEL)
time.sleep(0.1)

print("Switching Motor2 to POS_VEL Mode...")
Control.switchControlMode(Motor2, Control_Type.POS_VEL)
time.sleep(0.1)

# Verify mode
mode1 = Control.read_motor_param(Motor1, DM_variable.CTRL_MODE)
mode2 = Control.read_motor_param(Motor2, DM_variable.CTRL_MODE)
print(f"Motor1 mode: {mode1}, Motor2 mode: {mode2}")

# ============================
# ENABLE MOTORS INDIVIDUALLY
# ============================
print("Enabling Motor1...")
Control.enable(Motor1)
time.sleep(0.1)

print("Enabling Motor2...")
Control.enable(Motor2)
time.sleep(0.1)

# ============================
# SIMPLE TEST SEQUENCE
# ============================
def move_both(pos1, pos2, vel=3.0, wait=2.0):
    Control.control_Pos_Vel(Motor1, pos1, vel)
    Control.control_Pos_Vel(Motor2, pos2, vel)
    time.sleep(wait)

print("Moving motors...")

print("→ Move to 0 rad")
move_both(0.0, 0.0)

print("→ Move to +1.0 rad")
move_both(1.0, 1.0)

print("→ Move to -1.0 rad")
move_both(-1.0, -1.0)

print("→ Return to 0 rad")
move_both(0.0, 0.0)

# ============================
# SHUTDOWN
# ============================
print("Disabling motors...")
Control.disable(Motor1)
Control.disable(Motor2)

ser.close()
print("Done.")
