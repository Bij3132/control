import serial
import time
from DM_CAN import *
import keyboard
import numpy as np
from collections import deque
import sys
import os
from datetime import datetime

# =============================================================================
# CONFIGURATION
# =============================================================================
SERIAL_PORT = 'COM9'
MOTOR_ID = 0x01
CAN_HOST_ID = 0x11

KD = 1.0                     # Velocity damping gain
TARGET_VELOCITY = 0.0
VELOCITY_STEP = 1.0
MAX_VELOCITY = 20.0

DISPLAY_UPDATE_HZ = 10
LOG_DURATION = 300

DATA_DIR = "motor_test_data"
os.makedirs(DATA_DIR, exist_ok=True)

# =============================================================================
# CUSTOM MOTOR CONTROL (unchanged)
# =============================================================================
class CustomMotorControl(MotorControl):
    def recv(self):
        new_data = self.serial_.read_all()
        if len(new_data) == 0:
            return

        data_recv = b''.join([self.data_save, new_data])
        i = 0

        while i < len(data_recv) - 15:
            if data_recv[i] == 0xAA and data_recv[i+15] == 0x55:
                frame = data_recv[i:i+16]
                if frame[1] == 0x11:
                    motor_data = frame[8:16]

                    q_uint = (motor_data[0] << 8) | motor_data[1]
                    dq_uint = (motor_data[2] << 4) | (motor_data[3] >> 4)
                    tau_uint = ((motor_data[3] & 0xF) << 8) | motor_data[4]

                    pos = uint_to_float(q_uint, -12.5, 12.5, 16)
                    vel = uint_to_float(dq_uint, -45.0, 45.0, 12)
                    tau = uint_to_float(tau_uint, -20.0, 20.0, 12)

                    if MOTOR_ID in self.motors_map:
                        self.motors_map[MOTOR_ID].recv_data(pos, vel, tau)
                i += 16
            else:
                i += 1

        self.data_save = data_recv[i:] if i < len(data_recv) else bytes()

# =============================================================================
# LOGGER
# =============================================================================
class MotorLogger:
    def __init__(self):
        self.t = []
        self.pos = []
        self.vel = []
        self.tau = []
        self.start = time.time()

    def log(self, p, v, t):
        self.t.append(time.time() - self.start)
        self.pos.append(p)
        self.vel.append(v)
        self.tau.append(t)

    def save(self):
        fname = f"velocity_test_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = os.path.join(DATA_DIR, fname)
        data = np.column_stack((self.t, self.pos, self.vel, self.tau))
        np.savetxt(path, data, delimiter=',',
                   header="time,pos,vel,torque", comments='')
        print(f"\n✓ Data saved: {path}")

# =============================================================================
# INITIALIZE MOTOR
# =============================================================================
def initialize_motor():
    motor = Motor(DM_Motor_Type.DM6006, MOTOR_ID, CAN_HOST_ID)
    ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.1)
    ctrl = CustomMotorControl(ser)
    ctrl.addMotor(motor)

    print("→ Switching to MIT mode")
    ctrl.switchControlMode(motor, Control_Type.MIT)
    time.sleep(0.5)

    print("→ Enabling motor")
    ctrl.enable(motor)
    time.sleep(0.5)

    for _ in range(5):
        ctrl.controlMIT(motor, 0, 0, 0, 0, 0)
        time.sleep(0.05)

    print("✓ Motor ready")
    return motor, ctrl, ser

# =============================================================================
# VELOCITY CONTROL (MIT BUILT-IN ONLY)
# =============================================================================
def velocity_control(motor, controller):
    global KD, TARGET_VELOCITY

    logger = MotorLogger()
    print("\n=== MIT VELOCITY CONTROL MODE ===")
    print("W/S : Increase / decrease velocity")
    print("A/D : Decrease / increase KD")
    print("SPACE : Stop")
    print("Q : Quit\n")
    input("Press Enter to start...")

    try:
        while True:
            if keyboard.is_pressed('w'):
                TARGET_VELOCITY = min(TARGET_VELOCITY + VELOCITY_STEP, MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('s'):
                TARGET_VELOCITY = max(TARGET_VELOCITY - VELOCITY_STEP, -MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('a'):
                KD = max(0.0, KD - 0.1)
                time.sleep(0.2)
            elif keyboard.is_pressed('d'):
                KD += 0.1
                time.sleep(0.2)
            elif keyboard.is_pressed('space'):
                TARGET_VELOCITY = 0.0
                time.sleep(0.2)
            elif keyboard.is_pressed('q'):
                break

            controller.controlMIT(
                motor,
                0,                # KP
                KD,               # KD
                0,                # pos
                TARGET_VELOCITY,  # vel
                0                 # torque FF
            )

            p = motor.getPosition()
            v = motor.getVelocity()
            t = motor.getTorque()
            logger.log(p, v, t)

            print(
                f"\rVel: {v:+6.2f}  Target: {TARGET_VELOCITY:+6.2f}  "
                f"KD: {KD:4.2f}  Torque: {t:+6.2f}",
                end=""
            )

            time.sleep(0.02)

    finally:
        print("\nStopping motor…")
        for _ in range(10):
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)
        logger.save()

# =============================================================================
# SHUTDOWN
# =============================================================================
def shutdown(motor, controller, ser):
    controller.disable(motor)
    ser.close()
    print("✓ Shutdown complete")

# =============================================================================
# MAIN
# =============================================================================
if __name__ == "__main__":
    motor, controller, ser = initialize_motor()
    try:
        velocity_control(motor, controller)
    finally:
        shutdown(motor, controller, ser)

