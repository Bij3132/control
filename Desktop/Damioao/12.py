import serial
import time
from DM_CAN import *
import numpy as np
import os
from datetime import datetime
import pygame

# =============================================================================
# CONFIGURATION
# =============================================================================
SERIAL_PORT = 'COM9'

MOTOR_CONFIGS = [
    (0x01, 0x11),
    (0x02, 0x12),
    (0x03, 0x13),
    (0x04, 0x14),
]

KD = 1.0
TARGET_VELOCITY = 0.0
VELOCITY_STEP = 1.0
KD_STEP = 0.1
MAX_VELOCITY = 20.0

DATA_DIR = "motor_test_data"
os.makedirs(DATA_DIR, exist_ok=True)

# =============================================================================
# CUSTOM MOTOR CONTROL
# =============================================================================
class CustomMotorControl(MotorControl):
    def recv(self):
        new_data = self.serial_.read_all()
        if not new_data:
            return

        data_recv = b''.join([self.data_save, new_data])
        i = 0

        while i < len(data_recv) - 15:
            if data_recv[i] == 0xAA and data_recv[i + 15] == 0x55:
                frame = data_recv[i:i + 16]
                host_id = frame[1]
                motor_data = frame[8:16]

                q = (motor_data[0] << 8) | motor_data[1]
                dq = (motor_data[2] << 4) | (motor_data[3] >> 4)
                tau = ((motor_data[3] & 0xF) << 8) | motor_data[4]

                pos = uint_to_float(q, -12.5, 12.5, 16)
                vel = uint_to_float(dq, -45.0, 45.0, 12)
                tor = uint_to_float(tau, -20.0, 20.0, 12)

                for m in self.motors_map.values():
                    if m.host_id == host_id:
                        m.recv_data(pos, vel, tor)
                        break
                i += 16
            else:
                i += 1

        self.data_save = data_recv[i:]

# =============================================================================
# LOGGER
# =============================================================================
class MotorLogger:
    def __init__(self, motor_ids):
        self.data = {mid: {"t": [], "p": [], "v": [], "tau": []} for mid in motor_ids}
        self.start = time.time()

    def log(self, motor):
        d = self.data[motor.motor_id]
        d["t"].append(time.time() - self.start)
        d["p"].append(motor.getPosition())
        d["v"].append(motor.getVelocity())
        d["tau"].append(motor.getTorque())

    def save(self):
        for mid, d in self.data.items():
            fname = f"motor_{mid:02X}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            path = os.path.join(DATA_DIR, fname)
            np.savetxt(
                path,
                np.column_stack((d["t"], d["p"], d["v"], d["tau"])),
                delimiter=',',
                header="time,pos,vel,torque",
                comments=''
            )
            print(f"✓ Saved {path}")

# =============================================================================
# F710 INPUT (EDGE DETECTION)
# =============================================================================
class F710Input:
    def __init__(self):
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            raise RuntimeError("No joystick detected")

        self.js = pygame.joystick.Joystick(0)
        self.js.init()

        self.prev = {k: False for k in ["UP", "DOWN", "LB", "RB", "A", "BACK"]}

    def pressed(self, key, cur):
        edge = cur and not self.prev[key]
        self.prev[key] = cur
        return edge

    def read(self):
        pygame.event.pump()

        axis = -self.js.get_axis(1)
        return {
            "UP": self.pressed("UP", axis > 0.7),
            "DOWN": self.pressed("DOWN", axis < -0.7),
            "LB": self.pressed("LB", self.js.get_button(4)),
            "RB": self.pressed("RB", self.js.get_button(5)),
            "A": self.pressed("A", self.js.get_button(0)),
            "BACK": self.pressed("BACK", self.js.get_button(6)),
        }

# =============================================================================
# INITIALIZE MOTORS
# =============================================================================
def initialize_motors():
    ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.1)
    ctrl = CustomMotorControl(ser)

    motors = []
    for mid, hid in MOTOR_CONFIGS:
        m = Motor(DM_Motor_Type.DM6006, mid, hid)
        ctrl.addMotor(m)
        motors.append(m)

    for m in motors:
        ctrl.switchControlMode(m, Control_Type.MIT)
        time.sleep(0.1)
        ctrl.enable(m)
        time.sleep(0.1)

    return motors, ctrl, ser

# =============================================================================
# VELOCITY CONTROL
# =============================================================================
def velocity_control(motors, controller):
    global KD, TARGET_VELOCITY

    joy = F710Input()
    logger = MotorLogger([m.motor_id for m in motors])

    print("\n=== 4-MOTOR PRESS-BASED VELOCITY CONTROL ===")
    input("Press Enter to start...")

    try:
        while True:
            ev = joy.read()

            if ev["UP"]:
                TARGET_VELOCITY = min(TARGET_VELOCITY + VELOCITY_STEP, MAX_VELOCITY)
            if ev["DOWN"]:
                TARGET_VELOCITY = max(TARGET_VELOCITY - VELOCITY_STEP, -MAX_VELOCITY)

            if ev["LB"]:
                KD = max(0.0, KD - KD_STEP)
            if ev["RB"]:
                KD += KD_STEP

            if ev["A"]:
                TARGET_VELOCITY = 0.0

            if ev["BACK"]:
                break

            for m in motors:
                controller.controlMIT(m, 0, KD, 0, TARGET_VELOCITY, 0)
                logger.log(m)

            status = " | ".join(
                f"M{m.motor_id:02X}: {m.getVelocity():5.2f}"
                for m in motors
            )

            print(
                f"\rVelCmd:{TARGET_VELOCITY:5.2f}  KD:{KD:4.2f}  {status}",
                end=""
            )

            time.sleep(0.02)

    finally:
        for _ in range(10):
            for m in motors:
                controller.controlMIT(m, 0, 0, 0, 0, 0)
            time.sleep(0.05)
        logger.save()

# =============================================================================
# SHUTDOWN
# =============================================================================
def shutdown(motors, controller, ser):
    for m in motors:
        controller.disable(m)
    ser.close()
    print("\n✓ Shutdown complete")

# =============================================================================
# MAIN
# =============================================================================
if __name__ == "__main__":
    motors, controller, ser = initialize_motors()
    try:
        velocity_control(motors, controller)
    finally:
        shutdown(motors, controller, ser)
