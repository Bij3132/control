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
MOTOR_ID = 0x01
CAN_HOST_ID = 0x11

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
                if frame[1] == 0x11:
                    m = frame[8:16]

                    q = (m[0] << 8) | m[1]
                    dq = (m[2] << 4) | (m[3] >> 4)
                    tau = ((m[3] & 0xF) << 8) | m[4]

                    pos = uint_to_float(q, -12.5, 12.5, 16)
                    vel = uint_to_float(dq, -45.0, 45.0, 12)
                    tor = uint_to_float(tau, -20.0, 20.0, 12)

                    self.motors_map[MOTOR_ID].recv_data(pos, vel, tor)
                i += 16
            else:
                i += 1

        self.data_save = data_recv[i:]

# =============================================================================
# LOGGER
# =============================================================================
class MotorLogger:
    def __init__(self):
        self.t, self.p, self.v, self.tau = [], [], [], []
        self.start = time.time()

    def log(self, p, v, t):
        self.t.append(time.time() - self.start)
        self.p.append(p)
        self.v.append(v)
        self.tau.append(t)

    def save(self):
        fname = f"velocity_test_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = os.path.join(DATA_DIR, fname)
        np.savetxt(
            path,
            np.column_stack((self.t, self.p, self.v, self.tau)),
            delimiter=',',
            header="time,pos,vel,torque",
            comments=''
        )
        print(f"\n✓ Data saved: {path}")

# =============================================================================
# F710 INPUT WITH EDGE DETECTION
# =============================================================================
class F710Input:
    def __init__(self):
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            raise RuntimeError("No joystick detected")

        self.js = pygame.joystick.Joystick(0)
        self.js.init()

        self.prev = {
            "UP": False,
            "DOWN": False,
            "LB": False,
            "RB": False,
            "A": False,
            "BACK": False
        }

    def pressed(self, name, current):
        edge = current and not self.prev[name]
        self.prev[name] = current
        return edge

    def read(self):
        pygame.event.pump()

        axis = -self.js.get_axis(1)
        up = axis > 0.7
        down = axis < -0.7

        lb = self.js.get_button(4)
        rb = self.js.get_button(5)
        a = self.js.get_button(0)
        back = self.js.get_button(6)

        return {
            "UP": self.pressed("UP", up),
            "DOWN": self.pressed("DOWN", down),
            "LB": self.pressed("LB", lb),
            "RB": self.pressed("RB", rb),
            "A": self.pressed("A", a),
            "BACK": self.pressed("BACK", back)
        }

# =============================================================================
# INITIALIZE MOTOR
# =============================================================================
def initialize_motor():
    motor = Motor(DM_Motor_Type.DM6006, MOTOR_ID, CAN_HOST_ID)
    ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.1)
    ctrl = CustomMotorControl(ser)
    ctrl.addMotor(motor)

    ctrl.switchControlMode(motor, Control_Type.MIT)
    time.sleep(0.5)
    ctrl.enable(motor)
    time.sleep(0.5)

    return motor, ctrl, ser

# =============================================================================
# VELOCITY CONTROL
# =============================================================================
def velocity_control(motor, controller):
    global KD, TARGET_VELOCITY

    joy = F710Input()
    logger = MotorLogger()
    initial_position = motor.getPosition()

    print("\n=== PRESS-BASED VELOCITY CONTROL ===")
    print("UP / DOWN  : Speed ±1")
    print("LB / RB    : KD ±0.1")
    print("A          : Stop")
    print("BACK       : Quit\n")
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

            controller.controlMIT(motor, 0, KD, 0, TARGET_VELOCITY, 0)

            p = motor.getPosition()
            v = motor.getVelocity()
            t = motor.getTorque()
            logger.log(p, v, t)

            displacement = p - initial_position

            print(
            f"\r"
            f"Pos:{p:7.3f} rad  "
            f"Disp:{displacement:7.3f} rad  "
            f"Vel:{v:6.2f}  "
            f"Target:{TARGET_VELOCITY:6.2f}  "
            f"Kd:{KD:4.2f}  "
            f"τ_cmd:{t:6.2f}",
            end=""
            )



            # print(
            #     f"\rVel: {v:+6.2f}  Target: {TARGET_VELOCITY:+6.2f} "
            #     f"KD: {KD:4.2f}  Torque: {t:+6.2f}",
            #     end=""
            # )

            time.sleep(0.02)

    finally:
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
    print("\n✓ Shutdown complete")

# =============================================================================
# MAIN
# =============================================================================
if __name__ == "__main__":
    motor, controller, ser = initialize_motor()
    try:
        velocity_control(motor, controller)
    finally:
        shutdown(motor, controller, ser)
