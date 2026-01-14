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

# Initialize motors
Motor1 = Motor(DM_Motor_Type.DM4310, SlaveID=0x01, MasterID=0x11)
Motor2 = Motor(DM_Motor_Type.DM4310, SlaveID=0x03, MasterID=0x13)

MotorCtrl = MotorControl(ser)

# Keep your own list of motors
motors = [Motor1, Motor2]

# Add motors to controller
for motor in motors:
    MotorCtrl.addMotor(motor)

# -----------------------------
# Robust enable sequence with prints
# -----------------------------
print("Disabling all motors first...")
for motor in motors:
    try:
        MotorCtrl.disable(motor)
        print(f"Motor {motor.SlaveID}/{motor.MasterID} DISABLED")
    except Exception as e:
        print(f"Error disabling Motor {motor.SlaveID}/{motor.MasterID}: {e}")
    time.sleep(0.1)

print("\nSetting velocity mode for all motors...")
for motor in motors:
    try:
        MotorCtrl.control_Mode(motor, DM_Control_Mode.DM_Velocity)
        print(f"Motor {motor.SlaveID}/{motor.MasterID} set to VELOCITY mode")
    except Exception as e:
        print(f"Error setting mode for Motor {motor.SlaveID}/{motor.MasterID}: {e}")
    time.sleep(0.1)

print("\nEnabling motors sequentially...")
for motor in motors:
    try:
        MotorCtrl.enable(motor)
        print(f"Motor {motor.SlaveID}/{motor.MasterID} ENABLED successfully")
    except Exception as e:
        print(f"Error enabling Motor {motor.SlaveID}/{motor.MasterID}: {e}")
    time.sleep(0.1)

# -----------------------------
# Predefined positions
# -----------------------------
positions = [0, 120, 240]
position_tolerance = 2.0  # degrees
max_velocity = 1.0        # rad/s max velocity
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
    axis_val = joystick.get_axis(1)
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

        # Read motor positions in degrees
        current_deg1 = normalize_angle_deg(math.degrees(Motor1.getPosition()))
        current_deg2 = normalize_angle_deg(math.degrees(Motor2.getPosition()))

        # Read joystick
        joy_val = get_joystick_value()

        if abs(joy_val) > 0:  # joystick moved
            moving_to_target = False
            MotorCtrl.control_Vel(Motor1, joy_val * max_velocity)
            MotorCtrl.control_Vel(Motor2, joy_val * max_velocity)
        else:  # joystick released
            if not moving_to_target:
                target_deg = closest_target(current_deg1, positions)
                moving_to_target = True
                print(f"Joystick released, moving to nearest target: {target_deg}°")

            # Velocity-based move to target
            error_deg1 = normalize_angle_deg(target_deg - current_deg1)
            if error_deg1 > 180:
                error_deg1 -= 360
            error_deg2 = normalize_angle_deg(target_deg - current_deg2)
            if error_deg2 > 180:
                error_deg2 -= 360

            kp = 0.02
            vel_cmd1 = max(-max_velocity, min(max_velocity, kp * error_deg1))
            vel_cmd2 = max(-max_velocity, min(max_velocity, kp * error_deg2))

            if abs(error_deg1) <= position_tolerance:
                vel_cmd1 = 0
            if abs(error_deg2) <= position_tolerance:
                vel_cmd2 = 0

            MotorCtrl.control_Vel(Motor1, vel_cmd1)
            MotorCtrl.control_Vel(Motor2, vel_cmd2)

            if vel_cmd1 == 0 and vel_cmd2 == 0:
                moving_to_target = False

        # Print status periodically
        if time.perf_counter() >= next_print_time:
            print(f"M1: {current_deg1:.2f}°, M2: {current_deg2:.2f}°, Target: {target_deg}°, Joystick: {joy_val:.2f}")
            next_print_time += print_interval

        # Maintain fixed loop timing
        sleep_time = next_loop_time - time.perf_counter()
        if sleep_time > 0:
            time.sleep(sleep_time)
        next_loop_time += dt

except KeyboardInterrupt:
    print("Exiting...")

finally:
    # Disable motors safely on exit
    print("\nDisabling motors...")
    for motor in motors:
        try:
            MotorCtrl.disable(motor)
            print(f"Motor {motor.SlaveID}/{motor.MasterID} DISABLED")
        except Exception as e:
            print(f"Error disabling Motor {motor.SlaveID}/{motor.MasterID}: {e}")
    ser.close()
    print("Motors disabled, serial closed")
    pygame.quit()
