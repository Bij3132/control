import serial
import time
from DM_CAN import *
import keyboard
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
from collections import deque
import sys

# -----------------------------
# Configuration
# -----------------------------
SERIAL_PORT = 'COM9'
MOTOR_ID = 0x01
CAN_HOST_ID = 0x11

# Control Mode Selection
CONTROL_MODE = "TORQUE"  # Options: "TORQUE", "PD", "VELOCITY"

# PD Control Parameters
KP = 1.0
KD = 0.1
TARGET_POSITION = 0.0
POSITION_STEP = 0.5

# Torque Control Parameters
TORQUE_COMMAND = 0.0
TORQUE_STEP = 0.1
MAX_TORQUE = 3.0

# Velocity Control Parameters
TARGET_VELOCITY = 0.0
VELOCITY_STEP = 1.0
MAX_VELOCITY = 20.0

# Display Update Rate
DISPLAY_UPDATE_HZ = 10

# Logging Settings
LOG_DURATION = 200

# -----------------------------
# Data Logger Class
# -----------------------------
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
        """Reset the displacement reference"""
        self.initial_position = current_position
        print(f"✓ Displacement reset to 0 (current position: {current_position:.3f} rad)")

    def save_to_file(self, filename=None):
        if filename is None:
            filename = f"motor_data_{int(time.time())}.csv"

        times, pos, vel, disp, torq, tgt = self.get_arrays()
        data = np.column_stack((times, pos, vel, disp, torq, tgt))
        header = "Time(s),Position(rad),Velocity(rad/s),Displacement(rad),Torque(Nm),Target"
        np.savetxt(filename, data, delimiter=',', header=header, comments='')
        print(f"✓ Data saved to {filename}")

# -----------------------------
# Real-time Console Display
# -----------------------------
class ConsoleDisplay:
    def __init__(self):
        self.last_update = 0
        self.update_interval = 1.0 / DISPLAY_UPDATE_HZ

    def clear_lines(self, n=15):
        """Clear last n lines in console"""
        for _ in range(n):
            sys.stdout.write('\033[F')
            sys.stdout.write('\033[K')

    def display_torque_mode(self, position, velocity, torque, torque_cmd, displacement):
        current_time = time.time()
        if current_time - self.last_update < self.update_interval:
            return

        self.last_update = current_time
        self.clear_lines(12)

        print("=" * 75)
        print(f"  TORQUE CONTROL MODE - REAL-TIME DISPLAY")
        print("=" * 75)
        print(f"  Joint Angle:      {position:>10.4f} rad    ({np.degrees(position):>8.3f}°)")
        print(f"  Velocity:         {velocity:>10.4f} rad/s")
        print(f"  Displacement:     {displacement:>10.4f} rad    ({np.degrees(displacement):>8.3f}°)")
        print(f"  Torque Command:   {torque_cmd:>10.4f} Nm")
        print(f"  Motor Torque:     {torque:>10.4f} Nm")
        print("=" * 75)
        print(f"  Controls: W(+) S(-) SPACE(0) R(Reset Disp) P(Plot) L(Save) Q(Quit)")
        print("=" * 75)

    def display_pd_mode(self, position, velocity, torque, displacement, target_pos, kp, kd):
        current_time = time.time()
        if current_time - self.last_update < self.update_interval:
            return

        self.last_update = current_time
        self.clear_lines(15)

        error = target_pos - position

        print("=" * 75)
        print(f"  PD POSITION CONTROL MODE - REAL-TIME DISPLAY")
        print("=" * 75)
        print(f"  Joint Angle:      {position:>10.4f} rad    ({np.degrees(position):>8.3f}°)")
        print(f"  Target Position:  {target_pos:>10.4f} rad    ({np.degrees(target_pos):>8.3f}°)")
        print(f"  Position Error:   {error:>10.4f} rad    ({np.degrees(error):>8.3f}°)")
        print(f"  Velocity:         {velocity:>10.4f} rad/s")
        print(f"  Displacement:     {displacement:>10.4f} rad    ({np.degrees(displacement):>8.3f}°)")
        print(f"  Motor Torque:     {torque:>10.4f} Nm")
        print(f"  KP: {kp:>6.2f}   KD: {kd:>6.3f}")
        print("=" * 75)
        print(f"  Controls: ↑↓(Target) W/S(Kp) A/D(Kd) SPACE(0) R(Reset) P L Q")
        print("=" * 75)

    def display_velocity_mode(self, position, velocity, torque, displacement, target_vel, kd):
        current_time = time.time()
        if current_time - self.last_update < self.update_interval:
            return

        self.last_update = current_time
        self.clear_lines(14)

        vel_error = target_vel - velocity

        print("=" * 75)
        print(f"  VELOCITY CONTROL MODE - REAL-TIME DISPLAY")
        print("=" * 75)
        print(f"  Joint Angle:      {position:>10.4f} rad    ({np.degrees(position):>8.3f}°)")
        print(f"  Velocity:         {velocity:>10.4f} rad/s")
        print(f"  Target Velocity:  {target_vel:>10.4f} rad/s")
        print(f"  Velocity Error:   {vel_error:>10.4f} rad/s")
        print(f"  Displacement:     {displacement:>10.4f} rad    ({np.degrees(displacement):>8.3f}°)")
        print(f"  Motor Torque:     {torque:>10.4f} Nm")
        print(f"  KD: {kd:>6.3f}")
        print("=" * 75)
        print(f"  Controls: W/S(Target) A/D(Kd) SPACE(0) R(Reset) P L Q")
        print("=" * 75)

# -----------------------------
# Real-time Plotting
# -----------------------------
class RealtimePlotter:
    def __init__(self, logger, mode="TORQUE"):
        self.logger = logger
        self.mode = mode
        self.fig, self.axes = plt.subplots(4, 1, figsize=(14, 10))
        self.fig.suptitle(f'Real-time Motor Control Analysis - {mode} Mode',
                         fontsize=14, fontweight='bold')

        # Joint Angle
        self.line_pos, = self.axes[0].plot([], [], 'b-', label='Joint Angle', linewidth=2)
        if mode == "PD":
            self.line_target_pos, = self.axes[0].plot([], [], 'r--', label='Target', linewidth=2)
        self.axes[0].set_ylabel('Angle (rad)', fontsize=10, fontweight='bold')
        self.axes[0].legend(loc='upper right')
        self.axes[0].grid(True, alpha=0.3)

        # Velocity
        self.line_vel, = self.axes[1].plot([], [], 'g-', label='Velocity', linewidth=2)
        if mode == "VELOCITY":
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
        self.line_torque, = self.axes[3].plot([], [], 'r-', label='Torque Command', linewidth=2)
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
            elif self.mode == "VELOCITY":
                self.line_target_vel.set_data(times, tgt)

            for ax in self.axes:
                ax.relim()
                ax.autoscale_view()

        if self.mode == "PD":
            return self.line_pos, self.line_vel, self.line_disp, self.line_torque, self.line_target_pos
        elif self.mode == "VELOCITY":
            return self.line_pos, self.line_vel, self.line_disp, self.line_torque, self.line_target_vel
        else:
            return self.line_pos, self.line_vel, self.line_disp, self.line_torque

    def start(self):
        self.ani = FuncAnimation(self.fig, self.update, interval=50, blit=True)
        plt.show(block=False)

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
# Torque Control Mode
# -----------------------------
def torque_control_mode(motor, controller):
    global TORQUE_COMMAND

    logger = MotorDataLogger()
    display = ConsoleDisplay()

    print("\n=== TORQUE CONTROL MODE ===")
    print("Controls:")
    print("  W: Increase torque (+0.1 Nm)")
    print("  S: Decrease torque (-0.1 Nm)")
    print("  SPACE: Set torque to 0")
    print("  R: Reset displacement to 0")
    print("  P: Start/Stop real-time plot")
    print("  L: Save data to CSV")
    print("  Q: Quit\n")

    input("Press Enter to start...")

    plotter = None
    plot_active = False

    # Initial display setup
    for _ in range(12):
        print()

    try:
        while True:
            # Torque control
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
                # Get current position from motor
                pos = motor.getPosition()
                logger.reset_displacement(pos)
                time.sleep(0.3)
            elif keyboard.is_pressed('p'):
                if not plot_active:
                    plotter = RealtimePlotter(logger, mode="TORQUE")
                    plotter.start()
                    plot_active = True
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                break

            # Send torque command (KP=0, KD=0 for pure torque mode)
            controller.controlMIT(motor, 0, 0, 0, 0, TORQUE_COMMAND)

            # Get motor feedback using getter methods
            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()

            # Calculate displacement
            if logger.initial_position is None:
                logger.initial_position = position
            displacement = position - logger.initial_position

            # Log data
            logger.add_data(position, velocity, torque, TORQUE_COMMAND)

            # Update display
            display.display_torque_mode(position, velocity, torque, TORQUE_COMMAND, displacement)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nKeyboard interrupt detected")

    finally:
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file(f"torque_mode_{int(time.time())}.csv")

# -----------------------------
# PD Position Control Mode
# -----------------------------
def pd_position_control_mode(motor, controller):
    global KP, KD, TARGET_POSITION

    logger = MotorDataLogger()
    display = ConsoleDisplay()

    print("\n=== PD POSITION CONTROL MODE ===")
    print("Controls:")
    print("  Arrow Up/Down: Change target position (±0.5 rad)")
    print("  W/S: Increase/Decrease KP (±0.5)")
    print("  A/D: Decrease/Increase KD (±0.05)")
    print("  SPACE: Reset position to 0")
    print("  R: Reset displacement")
    print("  P: Start/Stop real-time plot")
    print("  L: Save data to CSV")
    print("  Q: Quit")
    print(f"\nInitial: KP={KP}, KD={KD}\n")

    input("Press Enter to start...")

    plotter = None
    plot_active = False

    # Initial display setup
    for _ in range(15):
        print()

    try:
        while True:
            # Position commands
            if keyboard.is_pressed('up'):
                TARGET_POSITION += POSITION_STEP
                time.sleep(0.2)
            elif keyboard.is_pressed('down'):
                TARGET_POSITION -= POSITION_STEP
                time.sleep(0.2)
            elif keyboard.is_pressed('space'):
                TARGET_POSITION = 0.0
                time.sleep(0.2)

            # KP adjustment
            elif keyboard.is_pressed('w'):
                KP += 0.5
                time.sleep(0.2)
            elif keyboard.is_pressed('s'):
                KP = max(0, KP - 0.5)
                time.sleep(0.2)

            # KD adjustment
            elif keyboard.is_pressed('a'):
                KD = max(0, KD - 0.05)
                time.sleep(0.2)
            elif keyboard.is_pressed('d'):
                KD += 0.05
                time.sleep(0.2)

            # Reset displacement
            elif keyboard.is_pressed('r'):
                pos = motor.getPosition()
                logger.reset_displacement(pos)
                time.sleep(0.3)

            # Plotting
            elif keyboard.is_pressed('p'):
                if not plot_active:
                    plotter = RealtimePlotter(logger, mode="PD")
                    plotter.start()
                    plot_active = True
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                break

            # Send PD control command
            controller.controlMIT(motor, KP, KD, TARGET_POSITION, 0, 0)

            # Get motor feedback
            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()

            # Calculate displacement
            if logger.initial_position is None:
                logger.initial_position = position
            displacement = position - logger.initial_position

            # Log data
            logger.add_data(position, velocity, torque, 0, target=TARGET_POSITION)

            # Update display
            display.display_pd_mode(position, velocity, torque, displacement, TARGET_POSITION, KP, KD)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nKeyboard interrupt detected")

    finally:
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file(f"pd_mode_{int(time.time())}.csv")

# -----------------------------
# Velocity Control Mode
# -----------------------------
def velocity_control_mode(motor, controller):
    global KD, TARGET_VELOCITY

    logger = MotorDataLogger()
    display = ConsoleDisplay()

    print("\n=== VELOCITY CONTROL MODE ===")
    print("Controls:")
    print("  W/S: Increase/Decrease target velocity")
    print("  A/D: Decrease/Increase KD")
    print("  SPACE: Set velocity to 0")
    print("  R: Reset displacement")
    print("  P: Start/Stop real-time plot")
    print("  L: Save data to CSV")
    print("  Q: Quit")
    print(f"\nInitial: KD={KD}\n")

    input("Press Enter to start...")

    plotter = None
    plot_active = False

    # Initial display setup
    for _ in range(14):
        print()

    try:
        while True:
            # Velocity commands
            if keyboard.is_pressed('w'):
                TARGET_VELOCITY = min(TARGET_VELOCITY + VELOCITY_STEP, MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('s'):
                TARGET_VELOCITY = max(TARGET_VELOCITY - VELOCITY_STEP, -MAX_VELOCITY)
                time.sleep(0.15)
            elif keyboard.is_pressed('space'):
                TARGET_VELOCITY = 0.0
                time.sleep(0.2)

            # KD adjustment
            elif keyboard.is_pressed('a'):
                KD = max(0, KD - 0.05)
                time.sleep(0.2)
            elif keyboard.is_pressed('d'):
                KD += 0.05
                time.sleep(0.2)

            # Reset displacement
            elif keyboard.is_pressed('r'):
                pos = motor.getPosition()
                logger.reset_displacement(pos)
                time.sleep(0.3)

            # Plotting
            elif keyboard.is_pressed('p'):
                if not plot_active:
                    plotter = RealtimePlotter(logger, mode="VELOCITY")
                    plotter.start()
                    plot_active = True
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                break

            # Send velocity control command (KP=0 for velocity mode)
            controller.controlMIT(motor, 0, KD, 0, TARGET_VELOCITY, 0)

            # Get motor feedback
            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()

            # Calculate displacement
            if logger.initial_position is None:
                logger.initial_position = position
            displacement = position - logger.initial_position

            # Log data
            logger.add_data(position, velocity, torque, 0, target=TARGET_VELOCITY)

            # Update display
            display.display_velocity_mode(position, velocity, torque, displacement, TARGET_VELOCITY, KD)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nKeyboard interrupt detected")

    finally:
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file(f"velocity_mode_{int(time.time())}.csv")

# -----------------------------
# Step Response Test (Any Mode)
# -----------------------------
def step_response_test(motor, controller, mode="PD"):
    """Automated step response test for position or velocity"""

    if mode == "PD":
        step_size = float(input("Enter position step (rad) [default=1.0]: ") or "1.0")
        kp = float(input("Enter KP [default=5.0]: ") or "5.0")
        kd = float(input("Enter KD [default=0.3]: ") or "0.3")
        duration = 3.0

        print(f"\n=== PD Step Response Test ===")
        print(f"Step: {step_size} rad, KP={kp}, KD={kd}")

    elif mode == "VELOCITY":
        step_size = float(input("Enter velocity step (rad/s) [default=10.0]: ") or "10.0")
        kd = float(input("Enter KD [default=0.3]: ") or "0.3")
        kp = 0
        duration = 2.0

        print(f"\n=== Velocity Step Response Test ===")
        print(f"Step: {step_size} rad/s, KD={kd}")

    print("Starting in 2 seconds...")
    time.sleep(2)

    logger = MotorDataLogger(max_samples=1000)
    display = ConsoleDisplay()
    start_time = time.time()

    # Initial display setup
    for _ in range(15):
        print()

    # Hold at 0
    while (time.time() - start_time) < 0.5:
        if mode == "PD":
            controller.controlMIT(motor, kp, kd, 0, 0, 0)
        else:
            controller.controlMIT(motor, 0, kd, 0, 0, 0)

        position = motor.getPosition()
        velocity = motor.getVelocity()
        torque = motor.getTorque()

        logger.add_data(position, velocity, torque, 0, target=0)
        time.sleep(0.01)

    print(f"\n→ Commanding step\n")

    # Step command
    while (time.time() - start_time) < duration:
        if mode == "PD":
            controller.controlMIT(motor, kp, kd, step_size, 0, 0)
        else:
            controller.controlMIT(motor, 0, kd, 0, step_size, 0)

        position = motor.getPosition()
        velocity = motor.getVelocity()
        torque = motor.getTorque()

        if logger.initial_position is None:
            logger.initial_position = position
        displacement = position - logger.initial_position

        logger.add_data(position, velocity, torque, 0, target=step_size)

        if mode == "PD":
            display.display_pd_mode(position, velocity, torque, displacement, step_size, kp, kd)
        else:
            display.display_velocity_mode(position, velocity, torque, displacement, step_size, kd)

        time.sleep(0.01)

    # Analyze and plot
    times, pos, vel, disp, torq, tgt = logger.get_arrays()

    if mode == "PD":
        # Position metrics
        error = tgt - pos
        settling_idx = np.where(np.abs(error) < 0.02 * np.abs(step_size))[0]
        if len(settling_idx) > 0:
            settling_time = times[settling_idx[0]]
            print(f"\n✓ Settling time (2%): {settling_time:.2f} s")

        max_overshoot = np.max(pos) - step_size
        overshoot_percent = (max_overshoot / step_size) * 100 if step_size != 0 else 0
        print(f"✓ Max overshoot: {max_overshoot:.3f} rad ({overshoot_percent:.1f}%)")

        steady_state_error = np.mean(error[-50:])
        print(f"✓ Steady-state error: {steady_state_error:.4f} rad")

    else:
        # Velocity metrics
        vel_error = tgt - vel
        rise_time_90_idx = np.where(np.abs(vel) >= 0.9 * np.abs(step_size))[0]
        if len(rise_time_90_idx) > 0:
            rise_time_90 = times[rise_time_90_idx[0]]
            print(f"\n✓ Rise time (90%): {rise_time_90:.2f} s")

        steady_state_vel = np.mean(vel[-50:])
        print(f"✓ Steady-state velocity: {steady_state_vel:.3f} rad/s")

    # Plot
    fig, axes = plt.subplots(4, 1, figsize=(14, 10))
    title = f'{mode} Step Response (Step={step_size}, KP={kp}, KD={kd})' if mode == "PD" else f'Velocity Step Response (Step={step_size} rad/s, KD={kd})'
    fig.suptitle(title, fontweight='bold')

    axes[0].plot(times, pos, 'b-', linewidth=2, label='Position')
    if mode == "PD":
        axes[0].plot(times, tgt, 'r--', linewidth=2, label='Target')
    axes[0].set_ylabel('Angle (rad)')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(times, vel, 'g-', linewidth=2, label='Velocity')
    if mode == "VELOCITY":
        axes[1].plot(times, tgt, 'r--', linewidth=2, label='Target')
    axes[1].set_ylabel('Velocity (rad/s)')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(times, disp, 'cyan', linewidth=2)
    axes[2].axhline(y=0, color='k', linestyle=':', alpha=0.5)
    axes[2].set_ylabel('Displacement (rad)')
    axes[2].grid(True, alpha=0.3)

    axes[3].plot(times, torq, 'r-', linewidth=2)
    axes[3].set_xlabel('Time (s)')
    axes[3].set_ylabel('Torque Command (Nm)')
    axes[3].grid(True, alpha=0.3)

    plt.tight_layout()
    filename = f'{mode.lower()}_step_response.png'
    plt.savefig(filename, dpi=150)
    print(f"✓ Plot saved as {filename}")
    plt.show()

    logger.save_to_file(f"{mode.lower()}_step_response.csv")

# -----------------------------
# Safe shutdown
# -----------------------------
def safe_shutdown(motor, controller, ser):
    print("\nStopping motor...")
    for i in range(10):
        controller.controlMIT(motor, 0, 0, 0, 0, 0)
        time.sleep(0.05)
    controller.disable(motor)
    ser.close()
    print("✓ Safe shutdown complete")

# -----------------------------
# Main Menu
# -----------------------------
def main_menu():
    print("\n" + "="*75)
    print("   DM6006 Motor Control Testing Suite")
    print("="*75)
    print("1. Torque Control Mode")
    print("2. PD Position Control Mode")
    print("3. Velocity Control Mode")
    print("4. PD Step Response Test")
    print("5. Velocity Step Response Test")
    print("6. Exit")
    print("="*75)

    choice = input("Select option (1-6): ")
    return choice

# -----------------------------
# Main Execution
# -----------------------------
if __name__ == "__main__":
    motor = None
    controller = None
    ser = None

    try:
        print("\n" + "="*75)
        print("   Initializing Motor System...")
        print("="*75)

        motor, controller, ser = initialize_motor()

        while True:
            choice = main_menu()

            if choice == '1':
                torque_control_mode(motor, controller)

            elif choice == '2':
                pd_position_control_mode(motor, controller)

            elif choice == '3':
                velocity_control_mode(motor, controller)

            elif choice == '4':
                step_response_test(motor, controller, mode="PD")

            elif choice == '5':
                step_response_test(motor, controller, mode="VELOCITY")

            elif choice == '6':
                print("Exiting...")
                break

            else:
                print("Invalid choice. Please select 1-6.")

    finally:
        if motor and controller and ser:
            safe_shutdown(motor, controller, ser)