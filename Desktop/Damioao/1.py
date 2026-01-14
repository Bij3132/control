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

# PD Control Parameters - START WITH THESE
KP = 1.0      # Position gain (start low)
KD = 0.1      # Damping gain (start low)
TORQUE = 0.0  # Feedforward torque

# Position Settings
TARGET_POSITION = 0.0  # rad (will change with keyboard)
POSITION_STEP = 0.5    # rad per key press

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

    # Zero the position
    print("Setting zero position...")
    controller.controlMIT(motor, 0, 0, 0, 0, 0)
    time.sleep(0.1)

    print("✓ Motor Ready")
    return motor, controller, ser

# -----------------------------
# Main PD Control Loop
# -----------------------------
def pd_control_test(motor, controller):
    global KP, KD, TORQUE, TARGET_POSITION

    print("\n=== PD Control Test ===")
    print("Controls:")
    print("  Arrow Up/Down: Change target position")
    print("  W/S: Increase/Decrease KP")
    print("  A/D: Increase/Decrease KD")
    print("  R/F: Increase/Decrease Torque")
    print("  SPACE: Reset position to 0")
    print("  Q: Quit")
    print(f"\nInitial: KP={KP}, KD={KD}, Torque={TORQUE}")

    try:
        while True:
            # Position commands
            if keyboard.is_pressed('up'):
                TARGET_POSITION += POSITION_STEP
                print(f"Target Position: {TARGET_POSITION:.2f} rad")
                time.sleep(0.2)
            elif keyboard.is_pressed('down'):
                TARGET_POSITION -= POSITION_STEP
                print(f"Target Position: {TARGET_POSITION:.2f} rad")
                time.sleep(0.2)
            elif keyboard.is_pressed('space'):
                TARGET_POSITION = 0.0
                print(f"Target Position: RESET to 0")
                time.sleep(0.2)

            # KP adjustment
            elif keyboard.is_pressed('w'):
                KP += 0.5
                print(f"KP: {KP:.2f}")
                time.sleep(0.2)
            elif keyboard.is_pressed('s'):
                KP = max(0, KP - 0.5)
                print(f"KP: {KP:.2f}")
                time.sleep(0.2)

            # KD adjustment
            elif keyboard.is_pressed('a'):
                KD = max(0, KD - 0.05)
                print(f"KD: {KD:.2f}")
                time.sleep(0.2)
            elif keyboard.is_pressed('d'):
                KD += 0.05
                print(f"KD: {KD:.2f}")
                time.sleep(0.2)

            # Torque adjustment
            elif keyboard.is_pressed('r'):
                TORQUE += 0.1
                print(f"Torque: {TORQUE:.2f}")
                time.sleep(0.2)
            elif keyboard.is_pressed('f'):
                TORQUE -= 0.1
                print(f"Torque: {TORQUE:.2f}")
                time.sleep(0.2)

            # Quit
            elif keyboard.is_pressed('q'):
                break

            # Send PD control command
            controller.controlMIT(motor, KP, KD, TARGET_POSITION, 0, TORQUE)

            time.sleep(0.02)  # 50 Hz

    except KeyboardInterrupt:
        print("\nKeyboard interrupt detected")

# -----------------------------
# Safe shutdown
# -----------------------------
def safe_shutdown(motor, controller, ser):
    print("\nStopping motor...")
    controller.controlMIT(motor, 0, 0, 0, 0, 0)
    time.sleep(0.1)
    controller.disable(motor)
    ser.close()
    print("✓ Safe shutdown complete")

# -----------------------------
# Main Execution
# -----------------------------
if __name__ == "__main__":
    motor = None
    controller = None
    ser = None
    try:
        motor, controller, ser = initialize_motor()
        pd_control_test(motor, controller)
    finally:
        if motor and controller and ser:
            safe_shutdown(motor, controller, ser)