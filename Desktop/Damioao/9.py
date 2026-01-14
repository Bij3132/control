import serial
import time
from DM_CAN import *
import keyboard
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
from collections import deque
import sys
import os
from datetime import datetime

# ============================================================================
# CONFIGURATION
# ============================================================================
SERIAL_PORT = 'COM9'
MOTOR_ID = 0x01
CAN_HOST_ID = 0x11

# Control Parameters
KP = 5.0
KD = 1
TARGET_POSITION = 0.0
POSITION_STEP = 0.5

TORQUE_COMMAND = 0.0
TORQUE_STEP = 0.1
MAX_TORQUE = 3.0

TARGET_VELOCITY = 0.0
VELOCITY_STEP = 1.0
MAX_VELOCITY = 20.0

DISPLAY_UPDATE_HZ = 10
LOG_DURATION = 200

# Create data directory
DATA_DIR = "motor_test_data"
if not os.path.exists(DATA_DIR):
    os.makedirs(DATA_DIR)
    print(f"✓ Created data directory: {DATA_DIR}")

# ============================================================================
# CUSTOM MOTOR CONTROL - MANUAL PARSING
# ============================================================================
class CustomMotorControl(MotorControl):
    """
    Custom implementation that manually parses your motor's data format.
    """

    def recv(self):
        """Custom recv that manually parses the motor's format"""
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

                    q_uint = np.uint16((np.uint16(motor_data[0]) << 8) | motor_data[1])
                    dq_uint = np.uint16((np.uint16(motor_data[2]) << 4) | (motor_data[3] >> 4))
                    tau_uint = np.uint16(((motor_data[3] & 0xf) << 8) | motor_data[4])

                    Q_MAX = 12.5
                    DQ_MAX = 45.0
                    TAU_MAX = 20.0

                    pos = uint_to_float(q_uint, -Q_MAX, Q_MAX, 16)
                    vel = uint_to_float(dq_uint, -DQ_MAX, DQ_MAX, 12)
                    tau = uint_to_float(tau_uint, -TAU_MAX, TAU_MAX, 12)

                    if MOTOR_ID in self.motors_map:
                        self.motors_map[MOTOR_ID].recv_data(pos, vel, tau)
                    if CAN_HOST_ID in self.motors_map:
                        self.motors_map[CAN_HOST_ID].recv_data(pos, vel, tau)

                i += 16
            else:
                i += 1

        if i < len(data_recv):
            self.data_save = data_recv[i:]
        else:
            self.data_save = bytes()

# ============================================================================
# DATA LOGGER
# ============================================================================
class MotorDataLogger:
    def __init__(self, max_samples=LOG_DURATION):
        self.max_samples = max_samples
        self.times = deque(maxlen=max_samples)
        self.positions = deque(maxlen=max_samples)
        self.velocities = deque(maxlen=max_samples)
        self.displacements = deque(maxlen=max_samples)
        self.torques = deque(maxlen=max_samples)
        self.targets = deque(maxlen=max_samples)
        self.start_time = time.time()
        self.initial_position = None

    def add_data(self, position, velocity, torque, torque_cmd, target=None):
        if self.initial_position is None:
            self.initial_position = position

        current_time = time.time() - self.start_time
        displacement = position - self.initial_position

        self.times.append(current_time)
        self.positions.append(position)
        self.velocities.append(velocity)
        self.displacements.append(displacement)
        self.torques.append(torque_cmd)
        self.targets.append(target if target is not None else 0.0)

    def get_arrays(self):
        return (
            np.array(self.times),
            np.array(self.positions),
            np.array(self.velocities),
            np.array(self.displacements),
            np.array(self.torques),
            np.array(self.targets)
        )

    def reset_displacement(self, current_position):
        self.initial_position = current_position
        print(f"\n✓ Displacement reset (current: {current_position:.3f} rad)")

    def save_to_file(self, filename=None, test_name=None):
        if filename is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            if test_name:
                filename = f"{test_name}_{timestamp}.csv"
            else:
                filename = f"motor_data_{timestamp}.csv"

        filepath = os.path.join(DATA_DIR, filename)

        times, pos, vel, disp, torq, tgt = self.get_arrays()
        data = np.column_stack((times, pos, vel, disp, torq, tgt))
        header = "Time(s),Position(rad),Velocity(rad/s),Displacement(rad),Torque(Nm),Target"
        np.savetxt(filepath, data, delimiter=',', header=header, comments='')
        print(f"\n✓ Data saved to {filepath}")
        return filepath

# ============================================================================
# CONSOLE DISPLAY
# ============================================================================
class ConsoleDisplay:
    def __init__(self):
        self.last_update = 0
        self.update_interval = 1.0 / DISPLAY_UPDATE_HZ

    def clear_lines(self, n=15):
        for _ in range(n):
            sys.stdout.write('\033[F')
            sys.stdout.write('\033[K')

    def display_torque(self, position, velocity, torque, torque_cmd, displacement):
        current_time = time.time()
        if current_time - self.last_update < self.update_interval:
            return

        self.last_update = current_time
        self.clear_lines(12)

        print("=" * 75)
        print(f"  TORQUE CONTROL MODE")
        print("=" * 75)
        print(f"  Angle:        {position:>10.4f} rad    ({np.degrees(position):>8.3f}°)")
        print(f"  Velocity:     {velocity:>10.4f} rad/s")
        print(f"  Displacement: {displacement:>10.4f} rad    ({np.degrees(displacement):>8.3f}°)")
        print(f"  Torque Cmd:   {torque_cmd:>10.4f} Nm")
        print(f"  Motor Torque: {torque:>10.4f} Nm")
        print("=" * 75)
        print(f"  W(+) S(-) SPACE(0) R(Reset) P(Plot) L(Save) Q(Quit)")
        print("=" * 75)

    def display_pd(self, position, velocity, torque, displacement, target_pos, kp, kd):
        current_time = time.time()
        if current_time - self.last_update < self.update_interval:
            return

        self.last_update = current_time
        self.clear_lines(15)

        error = target_pos - position

        print("=" * 75)
        print(f"  PD POSITION CONTROL MODE")
        print("=" * 75)
        print(f"  Angle:        {position:>10.4f} rad    ({np.degrees(position):>8.3f}°)")
        print(f"  Target:       {target_pos:>10.4f} rad    ({np.degrees(target_pos):>8.3f}°)")
        print(f"  Error:        {error:>10.4f} rad    ({np.degrees(error):>8.3f}°)")
        print(f"  Velocity:     {velocity:>10.4f} rad/s")
        print(f"  Displacement: {displacement:>10.4f} rad    ({np.degrees(displacement):>8.3f}°)")
        print(f"  Torque:       {torque:>10.4f} Nm")
        print(f"  KP: {kp:>6.2f}   KD: {kd:>6.3f}")
        print("=" * 75)
        print(f"  ↑↓(Target) W/S(Kp) A/D(Kd) SPACE(0) R(Reset) P(Plot) L Q")
        print("=" * 75)

    def display_velocity(self, position, velocity, torque, displacement, target_vel, kd):
        current_time = time.time()
        if current_time - self.last_update < self.update_interval:
            return

        self.last_update = current_time
        self.clear_lines(14)

        vel_error = target_vel - velocity

        print("=" * 75)
        print(f"  VELOCITY CONTROL MODE")
        print("=" * 75)
        print(f"  Angle:        {position:>10.4f} rad    ({np.degrees(position):>8.3f}°)")
        print(f"  Velocity:     {velocity:>10.4f} rad/s")
        print(f"  Target Vel:   {target_vel:>10.4f} rad/s")
        print(f"  Vel Error:    {vel_error:>10.4f} rad/s")
        print(f"  Displacement: {displacement:>10.4f} rad    ({np.degrees(displacement):>8.3f}°)")
        print(f"  Torque:       {torque:>10.4f} Nm")
        print(f"  KD: {kd:>6.3f}")
        print("=" * 75)
        print(f"  W/S(Target) A/D(Kd) SPACE(0) R(Reset) P(Plot) L Q")
        print("=" * 75)

# ============================================================================
# INITIALIZE
# ============================================================================
def initialize_motor():
    motor = Motor(DM_Motor_Type.DM6006, MOTOR_ID, CAN_HOST_ID)
    ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.1)
    controller = CustomMotorControl(ser)
    controller.addMotor(motor)

    print("Switching to MIT mode...")
    controller.switchControlMode(motor, Control_Type.MIT)
    time.sleep(0.5)

    print("Enabling motor...")
    controller.enable(motor)
    time.sleep(0.5)

    print("Verifying communication...")
    for i in range(5):
        controller.controlMIT(motor, 0, 0, 0, 0, 0)
        time.sleep(0.05)

    pos = motor.getPosition()
    vel = motor.getVelocity()
    tau = motor.getTorque()

    print(f"Position: {pos:.4f} rad ({np.degrees(pos):.2f}°)")
    print(f"Velocity: {vel:.4f} rad/s")
    print(f"Torque:   {tau:.4f} Nm")

    if abs(pos) > 0.01 or abs(vel) > 0.01 or abs(tau) > 0.01:
        print("✓ Motor responding!")
    else:
        print("⚠️  Warning: No response yet")

    print("✓ Ready")
    return motor, controller, ser

# ============================================================================
# REAL-TIME PLOTTING
# ============================================================================
class RealtimePlotter:
    def __init__(self, logger, mode="TORQUE"):
        self.logger = logger
        self.mode = mode
        self.fig, self.axes = plt.subplots(4, 1, figsize=(14, 10))
        self.fig.suptitle(f'Real-time Motor Control - {mode} Mode',
                         fontsize=14, fontweight='bold')

        # Position
        self.line_pos, = self.axes[0].plot([], [], 'b-', label='Position', linewidth=2)
        if mode == "PD":
            self.line_target_pos, = self.axes[0].plot([], [], 'r--', label='Target', linewidth=2)
        self.axes[0].set_ylabel('Angle (rad)', fontsize=10, fontweight='bold')
        self.axes[0].legend(loc='upper right')
        self.axes[0].grid(True, alpha=0.3)

        # Velocity
        self.line_vel, = self.axes[1].plot([], [], 'g-', label='Velocity', linewidth=2)
        if mode == "VELOCITY" or mode == "VELOCITY_TORQUE":
            self.line_target_vel, = self.axes[1].plot([], [], 'r--', label='Target', linewidth=2)
        self.axes[1].set_ylabel('Velocity (rad/s)', fontsize=10, fontweight='bold')
        self.axes[1].legend(loc='upper right')
        self.axes[1].grid(True, alpha=0.3)

        # Displacement
        self.line_disp, = self.axes[2].plot([], [], 'cyan', label='Displacement', linewidth=2)
        self.axes[2].axhline(y=0, color='k', linestyle=':', alpha=0.5)
        self.axes[2].set_ylabel('Displacement (rad)', fontsize=10, fontweight='bold')
        self.axes[2].legend(loc='upper right')
        self.axes[2].grid(True, alpha=0.3)

        # Torque
        self.line_torque, = self.axes[3].plot([], [], 'r-', label='Torque Cmd', linewidth=2)
        self.axes[3].axhline(y=0, color='k', linestyle=':', alpha=0.5)
        self.axes[3].set_xlabel('Time (s)', fontsize=10, fontweight='bold')
        self.axes[3].set_ylabel('Torque (Nm)', fontsize=10, fontweight='bold')
        self.axes[3].legend(loc='upper right')
        self.axes[3].grid(True, alpha=0.3)

        plt.tight_layout()

    def update(self, frame):
        times, pos, vel, disp, torq, tgt = self.logger.get_arrays()

        if len(times) > 0:
            self.line_pos.set_data(times, pos)
            self.line_vel.set_data(times, vel)
            self.line_disp.set_data(times, disp)
            self.line_torque.set_data(times, torq)

            if self.mode == "PD":
                self.line_target_pos.set_data(times, tgt)
            elif self.mode == "VELOCITY" or self.mode == "VELOCITY_TORQUE":
                self.line_target_vel.set_data(times, tgt)

            for ax in self.axes:
                ax.relim()
                ax.autoscale_view()

        if self.mode == "PD":
            return self.line_pos, self.line_vel, self.line_disp, self.line_torque, self.line_target_pos
        elif self.mode == "VELOCITY" or self.mode == "VELOCITY_TORQUE":
            return self.line_pos, self.line_vel, self.line_disp, self.line_torque, self.line_target_vel
        else:
            return self.line_pos, self.line_vel, self.line_disp, self.line_torque

    def start(self):
        self.ani = FuncAnimation(self.fig, self.update, interval=50, blit=True)
        plt.show(block=False)

# ============================================================================
# TORQUE CONTROL
# ============================================================================
def torque_control_mode(motor, controller):
    global TORQUE_COMMAND

    logger = MotorDataLogger()
    display = ConsoleDisplay()

    print("\n=== TORQUE CONTROL ===")
    print("W(+) S(-) SPACE(0) R(Reset) P(Plot) L(Save) Q(Quit)\n")
    input("Press Enter...")

    current_pos = motor.getPosition()
    logger.initial_position = current_pos
    print(f"✓ Displacement reset at start (position: {current_pos:.3f} rad, {np.degrees(current_pos):.2f}°)")
    time.sleep(0.5)

    plotter = None
    plot_active = False

    for _ in range(12):
        print()

    try:
        while True:
            if keyboard.is_pressed('w'):
                TORQUE_COMMAND = min(TORQUE_COMMAND + TORQUE_STEP, MAX_TORQUE)
                time.sleep(0.15)
            elif keyboard.is_pressed('s'):
                TORQUE_COMMAND = max(TORQUE_COMMAND - TORQUE_STEP, -MAX_TORQUE)
                time.sleep(0.15)
            elif keyboard.is_pressed('space'):
                TORQUE_COMMAND = 0.0
                time.sleep(0.2)
            elif keyboard.is_pressed('r'):
                logger.reset_displacement(motor.getPosition())
                time.sleep(0.3)
            elif keyboard.is_pressed('p'):
                if not plot_active:
                    plotter = RealtimePlotter(logger, mode="TORQUE")
                    plotter.start()
                    plot_active = True
                    print("\n✓ Plot started")
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file(test_name="torque_control")
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                print("\nStopping motor...")
                for i in range(10):
                    controller.controlMIT(motor, 0, 0, 0, 0, 0)
                    time.sleep(0.05)
                break

            controller.controlMIT(motor, 0, 0, 0, 0, TORQUE_COMMAND)
            time.sleep(0.01)

            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()

            if logger.initial_position is None:
                logger.initial_position = position
            displacement = position - logger.initial_position

            logger.add_data(position, velocity, torque, TORQUE_COMMAND)
            display.display_torque(position, velocity, torque, TORQUE_COMMAND, displacement)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nStopped")
    finally:
        print("\nEnsuring motor is stopped...")
        for i in range(10):
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)

        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file(test_name="torque_control_final")

# ============================================================================
# PD CONTROL
# ============================================================================
def pd_control_mode(motor, controller):
    global KP, KD, TARGET_POSITION

    logger = MotorDataLogger()
    display = ConsoleDisplay()

    print(f"\n=== PD CONTROL (KP={KP}, KD={KD}) ===")
    print("↑↓(Target) W/S(Kp) A/D(Kd) SPACE(0) R(Reset) P(Plot) L Q\n")
    input("Press Enter...")

    current_pos = motor.getPosition()
    logger.initial_position = current_pos
    TARGET_POSITION = current_pos
    print(f"✓ Displacement reset at start (position: {current_pos:.3f} rad, {np.degrees(current_pos):.2f}°)")
    print(f"✓ Target position set to current position: {TARGET_POSITION:.3f} rad")
    time.sleep(0.5)

    plotter = None
    plot_active = False

    for _ in range(15):
        print()

    try:
        while True:
            if keyboard.is_pressed('up'):
                TARGET_POSITION += POSITION_STEP
                time.sleep(0.2)
            elif keyboard.is_pressed('down'):
                TARGET_POSITION -= POSITION_STEP
                time.sleep(0.2)
            elif keyboard.is_pressed('space'):
                TARGET_POSITION = current_pos
                time.sleep(0.2)
            elif keyboard.is_pressed('w'):
                KP += 0.5
                time.sleep(0.2)
            elif keyboard.is_pressed('s'):
                KP = max(0, KP - 0.5)
                time.sleep(0.2)
            elif keyboard.is_pressed('a'):
                KD = max(0, KD - 0.05)
                time.sleep(0.2)
            elif keyboard.is_pressed('d'):
                KD += 0.05
                time.sleep(0.2)
            elif keyboard.is_pressed('r'):
                logger.reset_displacement(motor.getPosition())
                time.sleep(0.3)
            elif keyboard.is_pressed('p'):
                if not plot_active:
                    plotter = RealtimePlotter(logger, mode="PD")
                    plotter.start()
                    plot_active = True
                    print("\n✓ Plot started")
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file(test_name="pd_control")
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                print("\nStopping motor...")
                for i in range(10):
                    controller.controlMIT(motor, 0, 0, 0, 0, 0)
                    time.sleep(0.05)
                break

            controller.controlMIT(motor, KP, KD, TARGET_POSITION, 0, 0)
            time.sleep(0.01)

            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()

            if logger.initial_position is None:
                logger.initial_position = position
            displacement = position - logger.initial_position

            logger.add_data(position, velocity, torque, 0, target=TARGET_POSITION)
            display.display_pd(position, velocity, torque, displacement, TARGET_POSITION, KP, KD)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nStopped")
    finally:
        print("\nEnsuring motor is stopped...")
        for i in range(10):
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)

        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file(test_name="pd_control_final")

# ============================================================================
# VELOCITY CONTROL
# ============================================================================
def velocity_control_mode(motor, controller):
    global KD, TARGET_VELOCITY

    logger = MotorDataLogger()
    display = ConsoleDisplay()

    print(f"\n=== VELOCITY CONTROL (KD={KD}) ===")
    print("W/S(Target) A/D(Kd) SPACE(0) R(Reset) P(Plot) L Q\n")
    input("Press Enter...")

    current_pos = motor.getPosition()
    logger.initial_position = current_pos
    print(f"✓ Displacement reset at start (position: {current_pos:.3f} rad, {np.degrees(current_pos):.2f}°)")
    time.sleep(0.5)

    plotter = None
    plot_active = False

    for _ in range(14):
        print()

    try:
        while True:
            if keyboard.is_pressed('w'):
                TARGET_VELOCITY = min(TARGET_VELOCITY + VELOCITY_STEP, MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('s'):
                TARGET_VELOCITY = max(TARGET_VELOCITY - VELOCITY_STEP, -MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('space'):
                TARGET_VELOCITY = 0.0
                time.sleep(0.2)
            elif keyboard.is_pressed('a'):
                KD = max(0, KD - 0.05)
                time.sleep(0.2)
            elif keyboard.is_pressed('d'):
                KD += 0.05
                time.sleep(0.2)
            elif keyboard.is_pressed('r'):
                logger.reset_displacement(motor.getPosition())
                time.sleep(0.3)
            elif keyboard.is_pressed('p'):
                if not plot_active:
                    plotter = RealtimePlotter(logger, mode="VELOCITY")
                    plotter.start()
                    plot_active = True
                    print("\n✓ Plot started")
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file(test_name="velocity_control")
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                print("\nStopping motor...")
                for i in range(10):
                    controller.controlMIT(motor, 0, 0, 0, 0, 0)
                    time.sleep(0.05)
                break

            controller.controlMIT(motor, 0, KD, 0, TARGET_VELOCITY, 0)
            time.sleep(0.01)

            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()

            if logger.initial_position is None:
                logger.initial_position = position
            displacement = position - logger.initial_position

            logger.add_data(position, velocity, torque, 0, target=TARGET_VELOCITY)
            display.display_velocity(position, velocity, torque, displacement, TARGET_VELOCITY, KD)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nStopped")
    finally:
        print("\nEnsuring motor is stopped...")
        for i in range(10):
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)

        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file(test_name="velocity_control_final")

# ============================================================================
# VELOCITY TORQUE CONTROL (External Controller)
# ============================================================================
def velocity_torque_control_mode(motor, controller):
    global KD, TARGET_VELOCITY

    logger = MotorDataLogger()
    display = ConsoleDisplay()

    print(f"\n=== VELOCITY TORQUE CONTROL (External) - KD={KD} ===")
    print("This mode calculates torque externally: τ = Kd*e_vel + τ_ff")
    print("W/S(Target Vel) A/D(Kd) E/R(τ_ff) SPACE(Reset Vel)")
    print("Z(Reset Disp) P(Plot) L Q\n")
    input("Press Enter...")

    current_pos = motor.getPosition()
    logger.initial_position = current_pos
    TARGET_VELOCITY = 0.0
    feedforward_torque = 0.0
    torque_ff_step = 0.1
    velocity_step = 1.0

    print(f"✓ Displacement reset at start (position: {current_pos:.3f} rad, {np.degrees(current_pos):.2f}°)")
    print(f"✓ Target velocity set to: {TARGET_VELOCITY:.3f} rad/s")
    time.sleep(0.5)

    plotter = None
    plot_active = False

    for _ in range(16):
        print()

    try:
        while True:
            if keyboard.is_pressed('w'):
                TARGET_VELOCITY = min(TARGET_VELOCITY + velocity_step, MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('s'):
                TARGET_VELOCITY = max(TARGET_VELOCITY - velocity_step, -MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('space'):
                TARGET_VELOCITY = 0.0
                time.sleep(0.2)
            elif keyboard.is_pressed('a'):
                KD = max(0, KD - 0.05)
                time.sleep(0.2)
            elif keyboard.is_pressed('d'):
                KD += 0.05
                time.sleep(0.2)
            elif keyboard.is_pressed('e'):
                feedforward_torque = min(feedforward_torque + torque_ff_step, MAX_TORQUE)
                time.sleep(0.15)
            elif keyboard.is_pressed('r'):
                feedforward_torque = max(feedforward_torque - torque_ff_step, -MAX_TORQUE)
                time.sleep(0.15)
            elif keyboard.is_pressed('z'):
                logger.reset_displacement(motor.getPosition())
                time.sleep(0.3)
            elif keyboard.is_pressed('p'):
                if not plot_active:
                    plotter = RealtimePlotter(logger, mode="VELOCITY_TORQUE")
                    plotter.start()
                    plot_active = True
                    print("\n✓ Plot started")
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                filename = f"vel_torque_Kd{KD:.2f}_ff{feedforward_torque:.2f}"
                logger.save_to_file(test_name=filename)
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                print("\nStopping motor...")
                for i in range(10):
                    controller.controlMIT(motor, 0, 0, 0, 0, 0)
                    time.sleep(0.05)
                break

            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()

            error_velocity = TARGET_VELOCITY - velocity
            torque_command = KD * error_velocity + feedforward_torque
            torque_command = np.clip(torque_command, -MAX_TORQUE, MAX_TORQUE)

            controller.controlMIT(motor, 0, 0, 0, 0, torque_command)
            time.sleep(0.01)

            if logger.initial_position is None:
                logger.initial_position = position
            displacement = position - logger.initial_position

            logger.add_data(position, velocity, torque, torque_command, target=TARGET_VELOCITY)

            current_time = time.time()
            if current_time - display.last_update >= display.update_interval:
                display.last_update = current_time
                display.clear_lines(16)

                print("=" * 75)
                print(f"  VELOCITY TORQUE CONTROL MODE (External Controller)")
                print("=" * 75)
                print(f"  Angle:        {position:>10.4f} rad    ({np.degrees(position):>8.3f}°)")
                print(f"  Velocity:     {velocity:>10.4f} rad/s")
                print(f"  Target Vel:   {TARGET_VELOCITY:>10.4f} rad/s")
                print(f"  Vel Error:    {error_velocity:>10.4f} rad/s")
                print(f"  Displacement: {displacement:>10.4f} rad    ({np.degrees(displacement):>8.3f}°)")
                print(f"  Torque Cmd:   {torque_command:>10.4f} Nm")
                print(f"  Motor Torque: {torque:>10.4f} Nm")
                print(f"  Feedforward:  {feedforward_torque:>10.4f} Nm")
                print(f"  KD: {KD:>6.3f}")
                print("=" * 75)
                print(f"  W/S(Vel) A/D(Kd) E/R(τ_ff) SPACE(Reset) Z(Disp) P L Q")
                print("=" * 75)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nStopped")
    finally:
        print("\nEnsuring motor is stopped...")
        for i in range(10):
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)

        if plot_active and plotter:
            plt.close('all')

        filename = f"vel_torque_final_Kd{KD:.2f}_ff{feedforward_torque:.2f}"
        logger.save_to_file(test_name=filename)

# ============================================================================
# COAST-DOWN TEST (Friction Identification)
# ============================================================================
def coastdown_test_mode(motor, controller):
    """Friction identification through coast-down test"""

    logger = MotorDataLogger(max_samples=500)
    display = ConsoleDisplay()

    print("\n" + "="*75)
    print("   COAST-DOWN FRICTION TEST")
    print("="*75)
    print("\nPurpose: Identify friction torque for feedforward compensation")
    print("\nTest procedure:")
    print("  1. Motor spins up to target velocity")
    print("  2. Torque is set to 0 (motor coasts)")
    print("  3. Friction slows the motor down")
    print("  4. Data is recorded and saved")
    print("\nAnalysis will provide:")
    print("  - Friction torque (τ_friction)")
    print("  - Time constant (τ)")
    print("="*75)

    spin_velocity = input("\nEnter target spin velocity (rad/s, recommended 8-12): ")
    try:
        spin_velocity = float(spin_velocity)
        if spin_velocity < 3 or spin_velocity > 20:
            print("⚠️  Warning: Recommended range is 8-12 rad/s")
            if input("Continue anyway? (y/n): ").lower() != 'y':
                return
    except ValueError:
        print("❌ Invalid input. Using default: 10 rad/s")
        spin_velocity = 10.0

    input("\nPress Enter to start test...")

    print("\n" + "="*75)
    print("PHASE 1: SPIN-UP")
    print("="*75)
    print("Accelerating motor to target velocity...")

    # Spin up phase
    for i in range(50):
        controller.controlMIT(motor, 0, 0.8, 0, spin_velocity, 0)
        time.sleep(0.05)
        if i % 10 == 0:
            vel = motor.getVelocity()
            print(f"  Current velocity: {vel:.2f} rad/s")

    print("✓ Motor at speed")
    print("\nStarting coast-down in 2 seconds...")
    time.sleep(2)

    print("\n" + "="*75)
    print("PHASE 2: COAST-DOWN")
    print("="*75)
    print("Recording data... (will auto-stop when velocity < 0.5 rad/s)")

    start_time = time.time()

    for _ in range(16):
        print()

    try:
        while True:
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.01)

            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()

            logger.add_data(position, velocity, torque, 0, target=0)

            current_time = time.time()
            if current_time - display.last_update >= display.update_interval:
                display.last_update = current_time
                display.clear_lines(16)

                elapsed = current_time - start_time

                print("=" * 75)
                print(f"  COAST-DOWN TEST (Friction Identification)")
                print("=" * 75)
                print(f"  Time:         {elapsed:>10.2f} s")
                print(f"  Velocity:     {velocity:>10.4f} rad/s")
                print(f"  Position:     {position:>10.4f} rad")
                print(f"  Torque:       {torque:>10.4f} Nm")
                print("=" * 75)
                print(f"  Test will auto-stop when velocity < 0.5 rad/s")
                print(f"  Or press Q to stop manually")
                print("=" * 75)

            if abs(velocity) < 0.5:
                print("\n\n✓ Coast-down complete (velocity < 0.5 rad/s)")
                break

            if keyboard.is_pressed('q'):
                print("\n\n✓ Test stopped manually")
                break

            if current_time - start_time > 30:
                print("\n\n⚠️  Timeout reached (30s)")
                break

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\n\n⚠️  Test interrupted")

    # Save data
    filename = logger.save_to_file(test_name="coastdown")

    print("\n" + "="*75)
    print("   NEXT STEPS: FRICTION ANALYSIS")
    print("="*75)
    print(f"\n✓ Data saved to: {filename}")
    print("\nTo analyze friction:")
    print("  1. Run the analysis script (coastdown_analysis.py)")
    print("  2. Or manually:")
    print("     - Plot velocity vs time")
    print("     - Fit: v(t) = v0 * exp(-t/tau)")
    print("     - Calculate: τ_friction = I_wheel / tau")
    print("     - For DM6006: I_wheel ≈ 0.0001 kg·m²")
    print("\nExpected friction torque: 0.02 - 0.10 Nm (typical range)")
    print("="*75)

    input("\nPress Enter to return to menu...")

# ============================================================================
# SYSTEMATIC TEST MODE
# ============================================================================
def systematic_test_mode(motor, controller):
    """Guided systematic testing procedure"""

    print("\n" + "="*75)
    print("   SYSTEMATIC FEEDFORWARD TESTING")
    print("="*75)
    print("\nThis guided mode will walk you through:")
    print("  1. Friction identification (coast-down test)")
    print("  2. Baseline test (no feedforward)")
    print("  3. Feedforward test (with compensation)")
    print("  4. Multi-speed validation")
    print("\nEstimated time: 30-40 minutes")
    print("="*75)

    if input("\nStart systematic testing? (y/n): ").lower() != 'y':
        return

    # Test log
    test_log = {
        'friction': None,
        'baseline_error': None,
        'ff_error': None,
        'improvement': None
    }

    # ========================================================================
    # STEP 1: Friction Identification
    # ========================================================================
    print("\n" + "="*75)
    print(" STEP 1: FRICTION IDENTIFICATION")
    print("="*75)
    print("\nWe'll run a coast-down test to measure friction.")

    if input("Run coast-down test? (y/n): ").lower() == 'y':
        coastdown_test_mode(motor, controller)

        friction_str = input("\nEnter measured friction torque (Nm) from analysis: ")
        try:
            test_log['friction'] = float(friction_str)
            print(f"✓ Friction torque recorded: {test_log['friction']} Nm")
        except ValueError:
            print("⚠️  Using default: 0.08 Nm")
            test_log['friction'] = 0.08
    else:
        print("⚠️  Using default friction: 0.08 Nm")
        test_log['friction'] = 0.08

    # ========================================================================
    # STEP 2: Baseline Test (No Feedforward)
    # ========================================================================
    print("\n" + "="*75)
    print(" STEP 2: BASELINE TEST (No Feedforward)")
    print("="*75)
    print("\nTest parameters:")
    print(f"  - Target velocity: 5.0 rad/s")
    print(f"  - Kd: 0.55")
    print(f"  - Feedforward: 0.0 Nm")
    print("\nYou will:")
    print("  1. Set Kd = 0.55 (press D from 0.3 → 0.55)")
    print("  2. Press W 5 times (velocity 0 → 5 rad/s)")
    print("  3. Wait 10 seconds")
    print("  4. Press L to save")
    print("  5. Press Q to exit")

    input("\nPress Enter to start baseline test...")

    print("\n▶ Starting Mode 4 (Velocity Torque Control)")
    print("  Follow the instructions above!")

    # Run velocity torque control
    velocity_torque_control_mode(motor, controller)

    error_str = input("\nEnter steady-state velocity error from test (rad/s): ")
    try:
        test_log['baseline_error'] = float(error_str)
    except ValueError:
        test_log['baseline_error'] = None

    # ========================================================================
    # STEP 3: Feedforward Test
    # ========================================================================
    print("\n" + "="*75)
    print(" STEP 3: FEEDFORWARD TEST")
    print("="*75)
    print("\nTest parameters:")
    print(f"  - Target velocity: 5.0 rad/s")
    print(f"  - Kd: 0.55")
    print(f"  - Feedforward: {test_log['friction']:.2f} Nm")
    print("\nYou will:")
    print("  1. Set Kd = 0.55")
    print(f"  2. Set τ_ff = {test_log['friction']:.2f} Nm (press E)")
    print("  3. Press W 5 times (velocity 0 → 5 rad/s)")
    print("  4. Wait 10 seconds")
    print("  5. Press L to save")
    print("  6. Press Q to exit")

    input("\nPress Enter to start feedforward test...")

    print("\n▶ Starting Mode 4 (Velocity Torque Control)")
    print("  Don't forget to set feedforward!")

    velocity_torque_control_mode(motor, controller)

    error_str = input("\nEnter steady-state velocity error from test (rad/s): ")
    try:
        test_log['ff_error'] = float(error_str)
    except ValueError:
        test_log['ff_error'] = None

    # ========================================================================
    # RESULTS SUMMARY
    # ========================================================================
    print("\n" + "="*75)
    print("   TEST RESULTS SUMMARY")
    print("="*75)

    print(f"\nFriction torque:        {test_log['friction']:.4f} Nm")

    if test_log['baseline_error'] is not None:
        print(f"Baseline error:         {test_log['baseline_error']:.4f} rad/s")
    else:
        print(f"Baseline error:         Not recorded")

    if test_log['ff_error'] is not None:
        print(f"Feedforward error:      {test_log['ff_error']:.4f} rad/s")
    else:
        print(f"Feedforward error:      Not recorded")

    if test_log['baseline_error'] and test_log['ff_error']:
        improvement = ((test_log['baseline_error'] - test_log['ff_error']) /
                      test_log['baseline_error']) * 100
        test_log['improvement'] = improvement
        print(f"Improvement:            {improvement:.1f}%")

        if improvement > 80:
            print("\n✓✓✓ EXCELLENT! Feedforward working very well!")
        elif improvement > 50:
            print("\n✓✓ GOOD! Feedforward provides significant improvement.")
        elif improvement > 20:
            print("\n✓ OK. Some improvement, may need tuning.")
        else:
            print("\n⚠️  Limited improvement. Check friction estimate.")

    print("\nAll test data saved in: " + DATA_DIR)
    print("="*75)

    input("\nPress Enter to return to main menu...")

# ============================================================================
# SHUTDOWN
# ============================================================================
def safe_shutdown(motor, controller, ser):
    print("\n\nStopping motor...")
    for i in range(10):
        controller.controlMIT(motor, 0, 0, 0, 0, 0)
        time.sleep(0.05)
    controller.disable(motor)
    ser.close()
    print("✓ Motor disabled and connection closed")

# ============================================================================
# MAIN MENU
# ============================================================================
if __name__ == "__main__":
    motor = None
    controller = None
    ser = None

    try:
        print("\n" + "="*75)
        print("   DM6006 TRYD WHEEL CONTROL & TESTING SYSTEM")
        print("="*75)

        motor, controller, ser = initialize_motor()

        while True:
            print("\n" + "="*75)
            print("   MAIN MENU")
            print("="*75)
            print("\n   BASIC CONTROL MODES:")
            print("   1. Torque Control Mode")
            print("   2. PD Position Control Mode")
            print("   3. Velocity Control Mode (MIT Built-in)")
            print("   4. Velocity Torque Control Mode (External)")
            print("\n   TESTING MODES:")
            print("   5. Coast-Down Test (Friction Identification)")
            print("   6. Systematic Feedforward Testing (Guided)")
            print("\n   7. Exit")
            print("="*75)

            choice = input("\nSelect mode (1-7): ")

            if choice == '1':
                torque_control_mode(motor, controller)
            elif choice == '2':
                pd_control_mode(motor, controller)
            elif choice == '3':
                velocity_control_mode(motor, controller)
            elif choice == '4':
                velocity_torque_control_mode(motor, controller)
            elif choice == '5':
                coastdown_test_mode(motor, controller)
            elif choice == '6':
                systematic_test_mode(motor, controller)
            elif choice == '7':
                print("\nExiting...")
                break
            else:
                print("\n⚠️  Invalid choice. Please select 1-7.")

    except Exception as e:
        print(f"\n❌ Error: {e}")
        import traceback
        traceback.print_exc()

    finally:
        if motor and controller and ser:
            safe_shutdown(motor, controller, ser)

print("\n" + "="*75)
print("   Program Terminated")
print("="*75)

# STEP-BY-STEP TESTING GUIDE

## Phase 1: Setup & Verification (10 min)

### Step 1: Prepare Hardware
# ```
# ☐ Motor securely mounted
# ☐ Shaft can rotate freely
# ☐ CAN adapter connected (COM9)
# ☐ Power supply ready (24V, OFF)
# ☐ Emergency stop accessible
# ☐ Workspace clear