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

# Control parameters
KP_HOLD = 10.0               # Position gain for holding
KD_MIN = 1.3                 # KD at zero velocity
KD_MAX = 1.9                 # KD at max velocity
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
        self.kd = []
        self.kp = []
        self.start = time.time()

    def log(self, p, v, t, kd, kp):
        self.t.append(time.time() - self.start)
        self.pos.append(p)
        self.vel.append(v)
        self.tau.append(t)
        self.kd.append(kd)
        self.kp.append(kp)

    def save(self):
        fname = f"velocity_test_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = os.path.join(DATA_DIR, fname)
        data = np.column_stack((self.t, self.pos, self.vel, self.tau, self.kd, self.kp))
        np.savetxt(path, data, delimiter=',',
                   header="time,pos,vel,torque,kd,kp", comments='')
        print(f"\n✓ Data saved: {path}")

# =============================================================================
# KD CALCULATION
# =============================================================================
def calculate_kd(target_velocity):
    """
    Calculate KD based on target velocity magnitude.
    KD scales linearly from KD_MIN (at 0 velocity) to KD_MAX (at MAX_VELOCITY)
    """
    vel_magnitude = abs(target_velocity)
    kd = KD_MIN + (KD_MAX - KD_MIN) * (vel_magnitude / MAX_VELOCITY)
    return min(kd, KD_MAX)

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
# VELOCITY CONTROL WITH POSITION HOLD
# =============================================================================
def velocity_control(motor, controller):
    global TARGET_VELOCITY

    logger = MotorLogger()
    hold_position = motor.getPosition()
    
    print("\n=== MIT VELOCITY CONTROL - WITH POSITION HOLD ===")
    print("W : Increase velocity")
    print("S : Decrease velocity")
    print("SPACE : Stop and hold position")
    print("Q : Quit")
    print(f"\nKD Range: {KD_MIN} → {KD_MAX} (auto-scales with velocity)")
    print(f"KP Hold: {KP_HOLD} (active when stopped)\n")
    input("Press Enter to start...")

    last_target = 0.0
    
    try:
        while True:
            # Store previous target to detect changes
            prev_target = last_target
            
            # Handle keyboard input and update target
            if keyboard.is_pressed('w'):
                TARGET_VELOCITY = min(TARGET_VELOCITY + VELOCITY_STEP, MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('s'):
                TARGET_VELOCITY = max(TARGET_VELOCITY - VELOCITY_STEP, -MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('space'):
                # Capture position BEFORE setting velocity to 0
                hold_position = motor.getPosition()
                TARGET_VELOCITY = 0.0
                time.sleep(0.2)
            elif keyboard.is_pressed('q'):
                break

            # Detect when velocity JUST changed to 0 (from non-zero)
            if prev_target != 0.0 and TARGET_VELOCITY == 0.0:
                # User pressed 's' to bring velocity down to 0
                hold_position = motor.getPosition()
                print(f"\n[CAPTURED HOLD POSITION: {hold_position:.3f}]")
            
            last_target = TARGET_VELOCITY

            # Calculate control gains
            current_kd = calculate_kd(TARGET_VELOCITY)
            
            if TARGET_VELOCITY == 0.0:
                # STOPPED: Hold position with KP
                current_kp = KP_HOLD
                target_pos = hold_position
                target_vel = 0.0
            else:
                # MOVING: Pure velocity control, no position control
                current_kp = 0.0
                target_pos = 0.0
                target_vel = TARGET_VELOCITY

            # Send control command
            controller.controlMIT(
                motor,
                current_kp,
                current_kd,
                target_pos,
                target_vel,
                0
            )

            # Read and log motor state
            p = motor.getPosition()
            v = motor.getVelocity()
            t = motor.getTorque()
            logger.log(p, v, t, current_kd, current_kp)

            # Display status
            mode = "HOLD" if TARGET_VELOCITY == 0.0 else "MOVE"
            print(
                f"\r[{mode}] Vel: {v:+6.2f}  Target: {TARGET_VELOCITY:+6.2f}  "
                f"KP: {current_kp:4.1f}  KD: {current_kd:4.2f}  Pos: {p:+7.3f}  "
                f"Hold: {hold_position:+7.3f}  Err: {abs(p-hold_position):+6.3f}",
                end=""
            )

            time.sleep(0.02)

    finally:
        print("\n\nStopping and holding motor…")
        final_pos = motor.getPosition()
        for _ in range(20):
            controller.controlMIT(motor, KP_HOLD, KD_MIN, final_pos, 0, 0)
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