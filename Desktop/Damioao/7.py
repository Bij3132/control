import serial
import time
from DM_CAN import *
import keyboard
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
from collections import deque
import sys

# ============================================================================
# CONFIGURATION
# ============================================================================
SERIAL_PORT = 'COM9'
MOTOR_ID = 0x01
CAN_HOST_ID = 0x11

# Control Parameters
KP = 5.0
KD = 0.3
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

# ============================================================================
# CUSTOM MOTOR CONTROL - MANUAL PARSING
# ============================================================================
class CustomMotorControl(MotorControl):
    """
    Custom implementation that manually parses your motor's data format.
    Your motor sends: AA 11 08 11 00 00 00 11 [DATA: 8 bytes] 55
    Frame structure (16 bytes):
    [0] = 0xAA (start marker)
    [1] = 0x11 (CMD - motor feedback)
    [2] = 0x08 (?)
    [3] = 0x11 (CAN ID byte 0)
    [4] = 0x00 (CAN ID byte 1)
    [5] = 0x00 (CAN ID byte 2)
    [6] = 0x00 (CAN ID byte 3)
    [7] = 0x11 (?)
    [8-15] = Motor data (8 bytes: position, velocity, torque)
    [15] = 0x55 (end marker)
    """
    
    def recv(self):
        """Custom recv that manually parses the motor's format"""
        new_data = self.serial_.read_all()
        
        if len(new_data) == 0:
            return
        
        # Combine with saved data
        data_recv = b''.join([self.data_save, new_data])
        
        # Look for frames: AA ... 55 (16 bytes)
        i = 0
        frames_found = 0
        
        while i < len(data_recv) - 15:
            # Look for frame starting with AA and ending with 55 at position +15
            if data_recv[i] == 0xAA and data_recv[i+15] == 0x55:
                frame = data_recv[i:i+16]
                
                # Check if it's a motor feedback frame (CMD = 0x11)
                if frame[1] == 0x11:
                    frames_found += 1
                    
                    # Extract motor data from bytes 8-15
                    # Based on your analysis, data is at bytes 8-13
                    motor_data = frame[8:16]
                    
                    # Parse position, velocity, torque
                    # From your analysis: bytes 8-15 contain the encoded data
                    # Data format from standard DM protocol:
                    # Bytes 0-1: position (uint16)
                    # Bytes 2-3 (high nibble): velocity (uint12)
                    # Bytes 3-4 (low nibble + byte): kp (but for feedback this is torque)
                    
                    q_uint = np.uint16((np.uint16(motor_data[0]) << 8) | motor_data[1])
                    dq_uint = np.uint16((np.uint16(motor_data[2]) << 4) | (motor_data[3] >> 4))
                    tau_uint = np.uint16(((motor_data[3] & 0xf) << 8) | motor_data[4])
                    
                    # Convert to float using DM6006 limits
                    Q_MAX = 12.5
                    DQ_MAX = 45.0
                    TAU_MAX = 20.0
                    
                    pos = uint_to_float(q_uint, -Q_MAX, Q_MAX, 16)
                    vel = uint_to_float(dq_uint, -DQ_MAX, DQ_MAX, 12)
                    tau = uint_to_float(tau_uint, -TAU_MAX, TAU_MAX, 12)
                    
                    # Update motor state directly
                    # The CAN ID is in bytes 3-6, but we know it's our motor
                    if MOTOR_ID in self.motors_map:
                        self.motors_map[MOTOR_ID].recv_data(pos, vel, tau)
                    if CAN_HOST_ID in self.motors_map:
                        self.motors_map[CAN_HOST_ID].recv_data(pos, vel, tau)
                
                i += 16
            else:
                i += 1
        
        # Save remaining data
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
    
    def save_to_file(self, filename=None):
        if filename is None:
            filename = f"motor_data_{int(time.time())}.csv"
        
        times, pos, vel, disp, torq, tgt = self.get_arrays()
        data = np.column_stack((times, pos, vel, disp, torq, tgt))
        header = "Time(s),Position(rad),Velocity(rad/s),Displacement(rad),Torque(Nm),Target"
        np.savetxt(filename, data, delimiter=',', header=header, comments='')
        print(f"\n✓ Data saved to {filename}")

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
    controller = CustomMotorControl(ser)  # Using CUSTOM parser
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
        if mode == "PD" or mode == "PD_TORQUE":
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
            
            if self.mode == "PD" or self.mode == "PD_TORQUE":
                self.line_target_pos.set_data(times, tgt)
            elif self.mode == "VELOCITY":
                self.line_target_vel.set_data(times, tgt)
            
            for ax in self.axes:
                ax.relim()
                ax.autoscale_view()
        
        if self.mode == "PD" or self.mode == "PD_TORQUE":
            return self.line_pos, self.line_vel, self.line_disp, self.line_torque, self.line_target_pos
        elif self.mode == "VELOCITY":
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
    
    # Reset displacement at start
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
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                # Stop motor before exiting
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
        # Ensure motor stops
        print("\nEnsuring motor is stopped...")
        for i in range(10):
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)
        
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file()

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
    
    # Reset displacement at start AND set target to current position
    current_pos = motor.getPosition()
    logger.initial_position = current_pos
    TARGET_POSITION = current_pos  # Set target to current position to avoid rotation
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
                TARGET_POSITION = current_pos  # Reset to the initial position of this session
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
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                # Stop motor before exiting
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
        # Ensure motor stops
        print("\nEnsuring motor is stopped...")
        for i in range(10):
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)
        
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file()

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
    
    # Reset displacement at start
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
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                # Stop motor before exiting
                print("\nStopping motor...")
                for i in range(10):
                    controller.controlMIT(motor, 0, 0, 0, 0, 0)
                    time.sleep(0.05)
                break
            
            # Velocity control: KP=0, use KD for damping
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
        # Ensure motor stops
        print("\nEnsuring motor is stopped...")
        for i in range(10):
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)
        
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file()

# ============================================================================
# PD TORQUE CONTROL (External Controller) - WITH VELOCITY CONTROL
# ============================================================================
def pd_torque_control_mode(motor, controller):
    global KP, KD, TARGET_POSITION, TARGET_VELOCITY
    
    logger = MotorDataLogger()
    display = ConsoleDisplay()
    
    print(f"\n=== PD TORQUE CONTROL (External) - KP={KP}, KD={KD} ===")
    print("This mode calculates torque externally: τ = Kp*e_pos + Kd*e_vel + τ_ff")
    print("↑↓(Target Pos) I/K(Target Vel) W/S(Kp) A/D(Kd) E/R(τ_ff)")
    print("SPACE(Reset Pos) M(Reset Vel) Z(Reset Disp) P(Plot) L Q\n")
    input("Press Enter...")
    
    # Reset displacement at start AND set target to current position
    current_pos = motor.getPosition()
    logger.initial_position = current_pos
    TARGET_POSITION = current_pos
    TARGET_VELOCITY = 0.0  # Start with zero target velocity
    feedforward_torque = 0.0
    torque_ff_step = 0.1
    velocity_step = 1.0  # Step size for velocity changes
    
    print(f"✓ Displacement reset at start (position: {current_pos:.3f} rad, {np.degrees(current_pos):.2f}°)")
    print(f"✓ Target position set to current position: {TARGET_POSITION:.3f} rad")
    print(f"✓ Target velocity set to: {TARGET_VELOCITY:.3f} rad/s")
    time.sleep(0.5)
    
    plotter = None
    plot_active = False
    
    for _ in range(19):
        print()
    
    try:
        while True:
            # Position control
            if keyboard.is_pressed('up'):
                TARGET_POSITION += POSITION_STEP
                time.sleep(0.2)
            elif keyboard.is_pressed('down'):
                TARGET_POSITION -= POSITION_STEP
                time.sleep(0.2)
            elif keyboard.is_pressed('space'):
                TARGET_POSITION = current_pos
                time.sleep(0.2)
            
            # Velocity control
            elif keyboard.is_pressed('i'):
                TARGET_VELOCITY = min(TARGET_VELOCITY + velocity_step, MAX_VELOCITY)
                time.sleep(0.2)
            elif keyboard.is_pressed('k'):
                TARGET_VELOCITY = max(TARGET_VELOCITY - velocity_step, -MAX_VELOCITY)
                time.sleep(0.2)
            elif keyboard.is_pressed('m'):
                TARGET_VELOCITY = 0.0
                time.sleep(0.2)
            
            # Gain adjustments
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
            
            # Feedforward torque
            elif keyboard.is_pressed('e'):
                feedforward_torque = min(feedforward_torque + torque_ff_step, MAX_TORQUE)
                time.sleep(0.15)
            elif keyboard.is_pressed('r'):
                feedforward_torque = max(feedforward_torque - torque_ff_step, -MAX_TORQUE)
                time.sleep(0.15)
            
            # Other commands
            elif keyboard.is_pressed('z'):
                logger.reset_displacement(motor.getPosition())
                time.sleep(0.3)
            elif keyboard.is_pressed('p'):
                if not plot_active:
                    plotter = RealtimePlotter(logger, mode="PD_TORQUE")
                    plotter.start()
                    plot_active = True
                    print("\n✓ Plot started")
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                # Stop motor before exiting
                print("\nStopping motor...")
                for i in range(10):
                    controller.controlMIT(motor, 0, 0, 0, 0, 0)
                    time.sleep(0.05)
                break
            
            # Read current state
            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()
            
            # Calculate errors
            error_position = TARGET_POSITION - position
            error_velocity = TARGET_VELOCITY - velocity  # NOW uses target velocity!
            
            # Calculate control torque externally
            torque_command = KP * error_position + KD * error_velocity + feedforward_torque
            
            # Limit torque
            torque_command = np.clip(torque_command, -MAX_TORQUE, MAX_TORQUE)
            
            # Send as pure torque command (Kp=0, Kd=0 in MIT mode)
            controller.controlMIT(motor, 0, 0, 0, 0, torque_command)
            time.sleep(0.01)
            
            # Logging
            if logger.initial_position is None:
                logger.initial_position = position
            displacement = position - logger.initial_position
            
            logger.add_data(position, velocity, torque, torque_command, target=TARGET_POSITION)
            
            # Display
            current_time = time.time()
            if current_time - display.last_update >= display.update_interval:
                display.last_update = current_time
                display.clear_lines(19)
                
                print("=" * 75)
                print(f"  PD TORQUE CONTROL MODE (External Controller)")
                print("=" * 75)
                print(f"  Angle:        {position:>10.4f} rad    ({np.degrees(position):>8.3f}°)")
                print(f"  Target Pos:   {TARGET_POSITION:>10.4f} rad    ({np.degrees(TARGET_POSITION):>8.3f}°)")
                print(f"  Pos Error:    {error_position:>10.4f} rad    ({np.degrees(error_position):>8.3f}°)")
                print(f"  Velocity:     {velocity:>10.4f} rad/s")
                print(f"  Target Vel:   {TARGET_VELOCITY:>10.4f} rad/s")
                print(f"  Vel Error:    {error_velocity:>10.4f} rad/s")
                print(f"  Displacement: {displacement:>10.4f} rad    ({np.degrees(displacement):>8.3f}°)")
                print(f"  Torque Cmd:   {torque_command:>10.4f} Nm")
                print(f"  Motor Torque: {torque:>10.4f} Nm")
                print(f"  Feedforward:  {feedforward_torque:>10.4f} Nm")
                print(f"  KP: {KP:>6.2f}   KD: {KD:>6.3f}")
                print("=" * 75)
                print(f"  ↑↓(Pos) I/K(Vel) W/S(Kp) A/D(Kd) E/R(τ_ff) SPACE/M(Reset) Z P L Q")
                print("=" * 75)
            
            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nStopped")
    finally:
        # Ensure motor stops
        print("\nEnsuring motor is stopped...")
        for i in range(10):
            controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)
        
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file()

# ============================================================================
# SHUTDOWN
# ============================================================================
def safe_shutdown(motor, controller, ser):
    print("\n\nStopping...")
    for i in range(10):
        controller.controlMIT(motor, 0, 0, 0, 0, 0)
        time.sleep(0.05)
    controller.disable(motor)
    ser.close()
    print("✓ Done")

# ============================================================================
# MAIN
# ============================================================================
if __name__ == "__main__":
    motor = None
    controller = None
    ser = None
    
    try:
        print("\n" + "="*75)
        print("   DM6006 MOTOR CONTROL SYSTEM (Custom Parser)")
        print("="*75)
        
        motor, controller, ser = initialize_motor()
        
        while True:
            print("\n" + "="*75)
            print("   CONTROL MODES")
            print("="*75)
            print("1. Torque Control Mode")
            print("2. PD Position Control Mode")
            print("3. Velocity Control Mode")
            print("4. PD Torque Control Mode (External) - Position + Velocity")
            print("5. Exit")
            print("="*75)
            
            choice = input("\nSelect (1-5): ")
            
            if choice == '1':
                torque_control_mode(motor, controller)
            elif choice == '2':
                pd_control_mode(motor, controller)
            elif choice == '3':
                velocity_control_mode(motor, controller)
            elif choice == '4':
                pd_torque_control_mode(motor, controller)
            elif choice == '5':
                print("\nExiting...")
                break
            else:
                print("\n⚠️  Invalid choice")
    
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


## Key Features Added to Mode 4:

### **New Controls:**
# - **I / K keys**: Adjust target velocity (±1.0 rad/s)
# - **M key**: Reset target velocity to 0
# - **SPACE key**: Reset target position to initial
# - All previous controls remain the same

### **Display Updates:**
# - Shows both Target Position and Target Velocity
# - Shows both Position Error and Velocity Error
# - Clear indication of both control objectives

### **Control Equation:** τ = Kp*(θ_target - θ) + Kd*(ω_target - ω) + τ_ff