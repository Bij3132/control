#!/usr/bin/env python3
"""
4-motor MIT velocity control with F710 (press-based).
Motors 1 & 2 follow joystick sign; Motors 3 & 4 run opposite (inverted command).
"""

import serial
import time
from DM_CAN import *
import numpy as np
import os
from datetime import datetime
import pygame
import binascii
import math

# =============================================================================
# CONFIG
# =============================================================================
SERIAL_PORT = 'COM9'      # change if needed
BAUDRATE = 921600

MOTOR_IDS = [0x01, 0x02, 0x03, 0x04]
CAN_HOST_IDS = [0x11, 0x12, 0x13, 0x14]
NUM_MOTORS = len(MOTOR_IDS)

# Per-motor direction multipliers: 1 = normal, -1 = inverted
# M1, M2 normal; M3, M4 inverted as requested.
DIRECTION = [1, 1, -1, -1]

KD = 1.0
TARGET_VELOCITY = 0.0
VELOCITY_STEP = 1.0
KD_STEP = 0.1
MAX_VELOCITY = 20.0

DATA_DIR = "motor_test_data"
os.makedirs(DATA_DIR, exist_ok=True)

DEG = 180.0 / math.pi

# =============================================================================
# Custom frame parser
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
                motor_id = frame[2]
                if motor_id in self.motors_map:
                    payload = frame[8:16]
                    q = (payload[0] << 8) | payload[1]
                    dq = (payload[2] << 4) | (payload[3] >> 4)
                    tau = ((payload[3] & 0xF) << 8) | payload[4]
                    pos = uint_to_float(q, -12.5, 12.5, 16)
                    vel = uint_to_float(dq, -45.0, 45.0, 12)
                    tor = uint_to_float(tau, -20.0, 20.0, 12)
                    try:
                        self.motors_map[motor_id].recv_data(pos, vel, tor)
                    except Exception:
                        pass
                i += 16
            else:
                i += 1
        self.data_save = data_recv[i:] if i < len(data_recv) else bytes()

# =============================================================================
# Logger (per-motor)
# =============================================================================
class MotorLogger:
    def __init__(self, motor_ids):
        self.motor_ids = motor_ids
        self.start = time.time()
        self.data = {mid: {"t": [], "p": [], "v": [], "tau": []} for mid in motor_ids}

    def log(self, mid, p, v, t):
        self.data[mid]["t"].append(time.time() - self.start)
        self.data[mid]["p"].append(p)
        self.data[mid]["v"].append(v)
        self.data[mid]["tau"].append(t)

    def save(self):
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        for mid in self.motor_ids:
            d = self.data[mid]
            if len(d["t"]) == 0:
                print(f"⚠️  No data for motor {mid:02X}, skipping.")
                continue
            fname = f"motor_{mid:02X}_velocity_{ts}.csv"
            path = os.path.join(DATA_DIR, fname)
            np.savetxt(path,
                       np.column_stack((d["t"], d["p"], d["v"], d["tau"])),
                       delimiter=",",
                       header="time,pos,vel,torque",
                       comments="")
            print(f"✓ Saved: {path}")

# =============================================================================
# F710 input (edge-detection)
# =============================================================================
class F710Input:
    def __init__(self):
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            raise RuntimeError("No joystick detected. Connect F710 and try again.")
        self.js = pygame.joystick.Joystick(0)
        self.js.init()
        self.prev = {"UP": False, "DOWN": False, "LB": False, "RB": False, "A": False, "BACK": False}

    def pressed(self, name, current):
        edge = current and not self.prev[name]
        self.prev[name] = current
        return edge

    def read(self):
        pygame.event.pump()
        axis = -self.js.get_axis(1) if self.js.get_numaxes() > 1 else 0.0
        up = axis > 0.7
        down = axis < -0.7
        lb = self.js.get_button(4) if self.js.get_numbuttons() > 4 else False
        rb = self.js.get_button(5) if self.js.get_numbuttons() > 5 else False
        a = self.js.get_button(0) if self.js.get_numbuttons() > 0 else False
        back = self.js.get_button(6) if self.js.get_numbuttons() > 6 else False
        return {
            "UP": self.pressed("UP", up),
            "DOWN": self.pressed("DOWN", down),
            "LB": self.pressed("LB", lb),
            "RB": self.pressed("RB", rb),
            "A": self.pressed("A", a),
            "BACK": self.pressed("BACK", back)
        }

# =============================================================================
# Initialize motors
# =============================================================================
def initialize_motors():
    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.1)
    ctrl = CustomMotorControl(ser)
    motors = []
    for mid, hid in zip(MOTOR_IDS, CAN_HOST_IDS):
        m = Motor(DM_Motor_Type.DM6006, mid, hid)
        ctrl.addMotor(m)
        motors.append(m)
    for m in motors:
        try:
            ctrl.switchControlMode(m, Control_Type.MIT)
        except Exception:
            pass
    time.sleep(0.5)
    for m in motors:
        try:
            ctrl.enable(m)
        except Exception:
            pass
    time.sleep(0.5)
    for _ in range(3):
        for m in motors:
            try:
                ctrl.controlMIT(m, 0, 0, 0, 0, 0)
            except Exception:
                pass
        time.sleep(0.05)
    print("✓ Motors initialized (attempted)")
    return motors, ctrl, ser

# =============================================================================
# Velocity control loop with per-motor direction inversion
# =============================================================================
def velocity_control(motors, controller):
    global KD, TARGET_VELOCITY

    joy = F710Input()
    logger = MotorLogger(MOTOR_IDS)
    initial_positions = {MOTOR_IDS[i]: motors[i].getPosition() for i in range(len(motors))}

    print("\nUP/DOWN: speed ±1 | LB/RB: KD ±0.1 | A: stop | BACK: quit")
    input("Press Enter to start...")

    try:
        print("DEBUG: controller.motors_map keys =", list(controller.motors_map.keys()))
    except Exception:
        pass

    try:
        while True:
            controller.recv()  # must call to parse frames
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
                print("\nBACK -> exit")
                break

            # Send commands with per-motor direction applied
            for i, m in enumerate(motors):
                vel_cmd = DIRECTION[i] * TARGET_VELOCITY
                try:
                    controller.controlMIT(m, 0, KD, 0, vel_cmd, 0)
                except Exception:
                    pass

                mid = MOTOR_IDS[i]
                p = m.getPosition()
                v = m.getVelocity()
                t = m.getTorque()
                logger.log(mid, p, v, t)

            # Build display (one line)
            fields = []
            for i in range(NUM_MOTORS):
                m = motors[i]
                mid = MOTOR_IDS[i]
                p_rad = m.getPosition()
                d_rad = p_rad - initial_positions[mid]
                v = m.getVelocity()
                t = m.getTorque()
                p_deg = p_rad * DEG
                d_deg = d_rad * DEG
                fields.append(f"M{mid:02X}: P:{p_deg:7.1f}° Δ:{d_deg:+7.1f}° V:{v:+6.2f} τ:{t:+6.2f}")

            line = " | ".join(fields) + f" | Target:{TARGET_VELOCITY:6.1f} KD:{KD:4.2f}"
            print("\r" + line + " " * 10, end="", flush=True)

            time.sleep(0.02)

    finally:
        # stop motors & save logs
        for _ in range(5):
            for m in motors:
                try:
                    controller.controlMIT(m, 0, 0, 0, 0, 0)
                except Exception:
                    pass
            time.sleep(0.05)
        logger.save()

# =============================================================================
# Shutdown
# =============================================================================
def shutdown(motors, controller, ser):
    for m in motors:
        try:
            controller.disable(m)
        except Exception:
            pass
    try:
        ser.close()
    except Exception:
        pass
    print("\n✓ Shutdown complete")

# =============================================================================
# MAIN
# =============================================================================
if __name__ == "__main__":
    motors, controller, ser = initialize_motors()
    try:
        velocity_control(motors, controller)
    except Exception as e:
        print("\nERROR:", e)
    finally:
        shutdown(motors, controller, ser)
