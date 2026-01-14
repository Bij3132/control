import serial
import time
from DM_CAN import *

# -----------------------------
# 1. Configure Serial Port (Windows COM port)
# -----------------------------
com_port = "COM9"     # <-- change to your port
baud_rate = 921600
timeout = 0.5

try:
    ser = serial.Serial(port=com_port, baudrate=baud_rate, timeout=timeout)
    print(f"✔ Serial port {com_port} opened successfully")
except Exception as e:
    print(f"❌ Failed to open serial port {com_port}: {e}")
    exit(1)

# -----------------------------
# 2. Initialize One Motor
# -----------------------------
Motor1 = Motor(DM_Motor_Type.DM4310, SlaveID=0x01, MasterID=0x11)

# ❗ FIX: Remove debug=True (your library doesn't support it)
MotorCtrl = MotorControl(ser)
MotorCtrl.addMotor(Motor1)

# -----------------------------
# 3. Enable Motor
# -----------------------------
MotorCtrl.enable(Motor1)
print("Motor enabled")

# -----------------------------
# 4. Control Loop
# -----------------------------
dt = 0.01  # fast loop (10ms)
print_interval = 2.0  # print encoder every 2 seconds

next_loop_time = time.perf_counter() + dt
next_print_time = time.perf_counter() + print_interval

try:
    while True:
        # ---- Simple velocity command ----
        MotorCtrl.control_Vel(Motor1, 0.5)  # slow test speed

        # ---- Read feedback ----
        MotorCtrl.recv()

        # ---- Print encoder every 2 seconds ----
        if time.perf_counter() >= next_print_time:
            pos = Motor1.getPosition()
            print(f"[{time.strftime('%H:%M:%S')}] Encoder Position = {pos:.3f}")
            next_print_time += print_interval

        # ---- Maintain loop timing ----
        sleep_time = next_loop_time - time.perf_counter()
        if sleep_time > 0:
            time.sleep(sleep_time)
        next_loop_time += dt

except KeyboardInterrupt:
    print("Stopping loop...")

finally:
    # -----------------------------
    # 5. Disable Motor
    # -----------------------------
    MotorCtrl.disable(Motor1)
    ser.close()
    print("Motor disabled, serial closed")
