import serial
import time
from DM_CAN import *
import keyboard

# -----------------------------
# Configuration
# -----------------------------
SERIAL_PORT = 'COM9'
MOTOR_ID = 0x01
CAN_HOST_ID = 0x11

# MIT control parameters
KP = 0.0
KD = 0.3
TORQUE = 0.0  # Set to 0 for pure velocity control

# Velocity Settings
MAX_VEL = 20.0
SMOOTHING_ALPHA = 0.05

# -----------------------------
# Smoothing Algorithm
# -----------------------------
class ExponentialSmoother:
    def __init__(self, alpha, initial_value=0.0):  # ✅ Fixed
        self.alpha = alpha
        self.current_value = initial_value

    def update(self, target_value):
        self.current_value += self.alpha * (target_value - self.current_value)
        return self.current_value

# -----------------------------
# Initialize motor
# -----------------------------
def initialize_motor():
    motor = Motor(DM_Motor_Type.DM6006, MOTOR_ID, CAN_HOST_ID)
    ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.1)
    controller = MotorControl(ser)
    controller.addMotor(motor)

    print("Switching to MIT mode...")
    if not controller.switchControlMode(motor, Control_Type.MIT):
        print("Warning: Mode switch might have failed. Check connection.")

    time.sleep(0.5)

    print("Enabling motor...")
    controller.enable(motor)
    time.sleep(0.5)

    print("✓ Motor Ready")
    return motor, controller, ser

# -----------------------------
# Command Functions
# -----------------------------
def send_smooth_velocity(controller, motor, vel):
    controller.controlMIT(motor, KP, KD, 0.0, vel, TORQUE)  # ✅ Fixed

# -----------------------------
# Main loop
# -----------------------------
def main_loop(motor, controller):
    print("\nControls: W=Forward, S=Backward, Space=Stop, Q=Quit")
    print(f"Smoothing Factor (Alpha): {SMOOTHING_ALPHA}")

    velocity_smoother = ExponentialSmoother(SMOOTHING_ALPHA, 0.0)
    target_vel = 0.0

    try:
        while True:
            if keyboard.is_pressed('w'):
                target_vel = MAX_VEL
            elif keyboard.is_pressed('s'):
                target_vel = -MAX_VEL
            elif keyboard.is_pressed(' '):
                target_vel = 0.0
            elif keyboard.is_pressed('q'):
                break
            # Removed else block for cruise control behavior

            current_command_vel = velocity_smoother.update(target_vel)
            send_smooth_velocity(controller, motor, current_command_vel)
            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nKeyboard interrupt detected")

# -----------------------------
# Safe shutdown
# -----------------------------
def safe_shutdown(motor, controller, ser):
    print("\nStopping motor...")
    controller.disable(motor)
    ser.close()
    print("✓ Safe shutdown complete")

# -----------------------------
# Main Execution
# -----------------------------
if __name__ == "__main__":  # ✅ Fixed
    motor = None
    controller = None
    ser = None
    try:
        motor, controller, ser = initialize_motor()
        main_loop(motor, controller)
    finally:
        if motor and controller and ser:
            safe_shutdown(motor, controller, ser)