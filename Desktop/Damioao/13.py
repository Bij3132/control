import serial
import time
from DM_CAN import *
import pygame
import numpy as np
import os
from datetime import datetime

# =============================================================================
# CONFIGURATION
# =============================================================================
SERIAL_PORT = 'COM9'

MOTOR_IDS     = [0x01, 0x02, 0x03, 0x04]
CAN_HOST_IDS  = [0x11, 0x12, 0x13, 0x14]
NUM_MOTORS    = 4

# External PD velocity gains
KD = 1.0

TARGET_VELOCITY = 0.0
VELOCITY_STEP = 1.0
MAX_VELOCITY = 20.0
ENGAGE_VELOCITY_THRESHOLD = 0.5

MAX_TORQUE = 3.0
DEADZONE = 0.12
RS_AXIS_PREFERRED = [4, 3]

DATA_DIR = "motor_test_data"
os.makedirs(DATA_DIR, exist_ok=True)

# =============================================================================
# CUSTOM MOTOR CONTROL (unchanged)
# =============================================================================
class CustomMotorControl(MotorControl):
    def recv(self):
        new_data = self.serial_.read_all()
        if not new_data:
            return
        data_recv = b''.join([self.data_save, new_data])
        i = 0
        while i < len(data_recv) - 15:
            if data_recv[i] == 0xAA and data_recv[i+15] == 0x55:
                frame = data_recv[i:i+16]
                motor_data = frame[8:16]
                q_uint = (motor_data[0] << 8) | motor_data[1]
                dq_uint = (motor_data[2] << 4) | (motor_data[3] >> 4)
                tau_uint = ((motor_data[3] & 0xF) << 8) | motor_data[4]
                pos = uint_to_float(q_uint, -12.5, 12.5, 16)
                vel = uint_to_float(dq_uint, -45.0, 45.0, 12)
                tau = uint_to_float(tau_uint, -20.0, 20.0, 12)
                motor_id = frame[2]
                if motor_id in self.motors_map:
                    self.motors_map[motor_id].recv_data(pos, vel, tau)
                i += 16
            else:
                i += 1
        self.data_save = data_recv[i:]

# =============================================================================
# INITIALIZE MOTORS
# =============================================================================
def initialize_motors():
    ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.1)
    controller = CustomMotorControl(ser)

    motors = []
    for mid, hid in zip(MOTOR_IDS, CAN_HOST_IDS):
        m = Motor(DM_Motor_Type.DM6006, mid, hid)
        controller.addMotor(m)
        motors.append(m)

    for m in motors:
        controller.switchControlMode(m, Control_Type.MIT)
    time.sleep(0.5)

    for m in motors:
        controller.enable(m)
    time.sleep(0.5)

    # safety zero
    for _ in range(5):
        for m in motors:
            controller.controlMIT(m, 0, 0, 0, 0, 0)
        time.sleep(0.05)

    print("✓ All motors initialized and idle")
    return motors, controller, ser

# =============================================================================
# GAMEPAD
# =============================================================================
class Gamepad:
    def __init__(self):
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            raise RuntimeError("No joystick detected")
        self.j = pygame.joystick.Joystick(0)
        self.j.init()

    def read(self):
        pygame.event.pump()
        axes = [self.j.get_axis(i) for i in range(self.j.get_numaxes())]
        axes = [a if abs(a) > DEADZONE else 0.0 for a in axes]
        hat = self.j.get_hat(0)
        buttons = [self.j.get_button(i) for i in range(self.j.get_numbuttons())]
        return axes, hat, buttons

# =============================================================================
# MULTI-MOTOR VELOCITY PD CONTROL
# =============================================================================
def velocity_pd_control(motors, controller):
    global TARGET_VELOCITY, KPV, KDV

    gp = Gamepad()
    armed = False
    commanded = False
    prev_error = np.zeros(NUM_MOTORS)
    prev_time = time.time()
    initial_positions = [m.getPosition() for m in motors]

    print("\nSTART = ARM | BACK = DISARM | Y = EMERGENCY STOP")
    print("Right stick = velocity | D-pad = step velocity\n")

    while True:
        axes, hat, buttons = gp.read()

        # START (7) arm
        if buttons[7]:
            armed = True
            commanded = False
            print("\nARMED")

        # BACK (6) disarm
        if buttons[6]:
            armed = False
            TARGET_VELOCITY = 0.0
            for m in motors:
                controller.controlMIT(m, 0, 0, 0, 0, 0)
            print("\nDISARMED")

        # Y (3) emergency
        if buttons[3]:
            armed = False
            TARGET_VELOCITY = 0.0
            for m in motors:
                controller.controlMIT(m, 0, 0, 0, 0, 0)
            print("\nEMERGENCY STOP")

        # Right stick Y
        stick = -axes[4] if len(axes) > 4 else 0.0
        if armed and abs(stick * MAX_VELOCITY) > ENGAGE_VELOCITY_THRESHOLD:
            TARGET_VELOCITY = stick * MAX_VELOCITY
            commanded = True

        # D-pad
        if armed and hat[1] == 1:
            TARGET_VELOCITY = min(TARGET_VELOCITY + VELOCITY_STEP, MAX_VELOCITY)
            commanded = True
        if armed and hat[1] == -1:
            TARGET_VELOCITY = max(TARGET_VELOCITY - VELOCITY_STEP, -MAX_VELOCITY)
            commanded = True

        now = time.time()
        dt = max(1e-3, now - prev_time)

        for i, m in enumerate(motors):
            v = m.getVelocity()
            if armed and commanded and abs(TARGET_VELOCITY) > ENGAGE_VELOCITY_THRESHOLD:
                e = TARGET_VELOCITY - v
                de = (e - prev_error[i]) / dt
                tau = np.clip(KPV * e + KDV * de, -MAX_TORQUE, MAX_TORQUE)
                controller.controlMIT(m, 0, 0, 0, 0, tau)
                prev_error[i] = e
            else:
                controller.controlMIT(m, 0, 0, 0, 0, 0)
                prev_error[i] = 0.0

        prev_time = now

        # DISPLAY
        disp = []
        for i, m in enumerate(motors):
            p = m.getPosition()
            v = m.getVelocity()
            d = p - initial_positions[i]
            disp.append(f"M{i+1}: Pos {p:6.2f} Disp {d:6.2f} Vel {v:6.2f}")

        print(
            f"\r{' | '.join(disp)}  Target {TARGET_VELOCITY:6.2f}",
            end=""
        )

        time.sleep(0.02)

# =============================================================================
# MAIN
# =============================================================================
if __name__ == "__main__":
    motors, controller, ser = initialize_motors()
    try:
        velocity_pd_control(motors, controller)
    finally:
        for m in motors:
            controller.disable(m)
        ser.close()
        print("\n✓ Shutdown complete")
