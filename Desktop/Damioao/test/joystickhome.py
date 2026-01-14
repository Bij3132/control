import serial
import time
import math
from DM_CAN import *
import pygame

# -----------------------------
# Helper functions
# -----------------------------
def normalize_angle_deg(angle_deg):
    """Normalize any angle to [0, 360) degrees."""
    return angle_deg % 360

def closest_target(current_deg, targets):
    """Return the closest target (0,120,240) to current_deg."""
    diffs = [(abs(normalize_angle_deg(current_deg - t)), t) for t in targets]
    return min(diffs, key=lambda x: x[0])[1]

# -----------------------------
# Serial Port & Motor Setup
# -----------------------------
ser = serial.Serial("COM9", 921600, timeout=0.5)

Motor1 = Motor(DM_Motor_Type.DM4310, SlaveID=0x01, MasterID=0x11)
MotorCtrl = MotorControl(ser)
MotorCtrl.addMotor(Motor1)
MotorCtrl.enable(Motor1)
print("Motor enabled with torque")

# -----------------------------
# Predefined positions
# -----------------------------
positions = [0, 120, 240]
position_tolerance = 2.0  # degrees
max_velocity = 1.0        # rad/s max velocity when moving to target
dt = 0.01
print_interval = 1.0

next_loop_time = time.perf_counter() + dt
next_print_time = time.perf_counter() + print_interval

# -----------------------------
# Initialize Joystick
# -----------------------------
pygame.init()
pygame.joystick.init()

if pygame.joystick.get_count() == 0:
    print("No joystick found!")
    exit()

joystick = pygame.joystick.Joystick(0)
joystick.init()
print(f"Joystick detected: {joystick.get_name()}")

def get_joystick_value():
    """Return joystick vertical axis (-1 to 1)."""
    pygame.event.pump()
    axis_val = joystick.get_axis(1)  # vertical axis
    if abs(axis_val) < 0.05:
        axis_val = 0  # deadzone
    return -axis_val  # invert if needed

# -----------------------------
# Main loop
# -----------------------------
try:
    moving_to_target = False
    target_deg = 0

    while True:
        MotorCtrl.recv()
        current_deg = normalize_angle_deg(math.degrees(Motor1.getPosition()))

        # -----------------------------
        # Read joystick
        # -----------------------------
        joy_val = get_joystick_value()

        if abs(joy_val) > 0:  # joystick moved
            moving_to_target = False
            MotorCtrl.control_Vel(Motor1, joy_val * max_velocity)
        else:  # joystick released
            if not moving_to_target:
                target_deg = closest_target(current_deg, positions)
                moving_to_target = True
                print(f"Joystick released, moving to nearest target: {target_deg}°")

            # -----------------------------
            # Velocity-based move to target
            # -----------------------------
            error_deg = normalize_angle_deg(target_deg - current_deg)
            if error_deg > 180:
                error_deg -= 360  # shortest path

            kp = 0.02
            vel_cmd = max(-max_velocity, min(max_velocity, kp * error_deg))

            if abs(error_deg) <= position_tolerance:
                vel_cmd = 0
                moving_to_target = False

            MotorCtrl.control_Vel(Motor1, vel_cmd)

        # -----------------------------
        # Print status
        # -----------------------------
        if time.perf_counter() >= next_print_time:
            print(f"Current: {current_deg:.2f}°, Target: {target_deg}°, Joystick: {joy_val:.2f}")
            next_print_time += print_interval

        # -----------------------------
        # Fixed loop timing
        # -----------------------------
        sleep_time = next_loop_time - time.perf_counter()
        if sleep_time > 0:
            time.sleep(sleep_time)
        next_loop_time += dt

except KeyboardInterrupt:
    print("Exiting...")

finally:
    MotorCtrl.disable(Motor1)
    ser.close()
    print("Motor disabled, serial closed")
    pygame.quit()
