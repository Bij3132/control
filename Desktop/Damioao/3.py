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
# FIXED MOTOR CONTROL WRAPPER
# ============================================================================
class FixedMotorControl(MotorControl):
    """
    Wrapper to fix byte order issue in your motor's serial communication.
    Your motor sends frames: AA 11 08 11 00 00 00 11 ... 1C 55
    Library expects frames:  55 1C ... 11 00 00 00 11 08 11 AA
    This wrapper reverses each 16-byte frame before processing.
    """
    
    def recv(self):
        """Override recv() to reverse byte order before packet extraction"""
        # Read new data from serial
        new_data = self.serial_.read_all()
        
        if len(new_data) == 0:
            return
        
        # Combine with any saved incomplete data from previous read
        data_recv = b''.join([self.data_save, new_data])
        
        # Process in 16-byte chunks, reversing each frame
        fixed_data = bytearray()
        i = 0
        
        while i + 16 <= len(data_recv):
            frame = data_recv[i:i+16]
            # Reverse the entire 16-byte frame so library can parse it
            reversed_frame = bytes(reversed(frame))
            fixed_data.extend(reversed_frame)
            i += 16
        
        # Save any remaining incomplete data for next read
        if i < len(data_recv):
            self.data_save = data_recv[i:]
        else:
            self.data_save = bytes()
        
        # Extract and process packets using parent class methods
        # Use name mangling for private methods: _ClassName__method
        packets = self._MotorControl__extract_packets(bytes(fixed_data))
        
        if len(packets) > 0:
            for packet in packets:
                data = packet[7:15]
                CANID = (packet[6] << 24) | (packet[5] << 16) | (packet[4] << 8) | packet[3]
                CMD = packet[1]
                self._MotorControl__process_packet(data, CANID, CMD)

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
        print(f"  Controls: W(+) S(-) SPACE(0) R(Reset) P(Plot) L(Save) Q(Quit)")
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
        
        # Joint Angle
        self.line_pos, = self.axes[0].plot([], [], 'b-', label='Position', linewidth=2)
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

# ============================================================================
# MOTOR INITIALIZATION
# ============================================================================
def initialize_motor():
    """Initialize motor with fixed controller"""
    motor = Motor(DM_Motor_Type.DM6006, MOTOR_ID, CAN_HOST_ID)
    ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.1)
    controller = FixedMotorControl(ser)  # Using FIXED wrapper
    controller.addMotor(motor)

    print("Switching to MIT mode...")
    controller.switchControlMode(motor, Control_Type.MIT)
    time.sleep(0.5)

    print("Enabling motor...")
    controller.enable(motor)
    time.sleep(0.5)
    
    # Verify communication
    print("Verifying communication...")
    for i in range(5):
        controller.controlMIT(motor, 0, 0, 0, 0, 0)
        time.sleep(0.05)
    
    pos = motor.getPosition()
    vel = motor.getVelocity()
    tau = motor.getTorque()
    
    print(f"Initial Position: {pos:.4f} rad ({np.degrees(pos):.2f}°)")
    print(f"Initial Velocity: {vel:.4f} rad/s")
    print(f"Initial Torque:   {tau:.4f} Nm")
    
    if abs(pos) > 0.01 or abs(vel) > 0.01 or abs(tau) > 0.01:
        print("✓ Motor responding correctly!")
    else:
        print("⚠️  Warning: Motor may not be responding")
    
    print("✓ Motor Ready")
    return motor, controller, ser

# ============================================================================
# TORQUE CONTROL MODE
# ============================================================================
def torque_control_mode(motor, controller):
    global TORQUE_COMMAND
    
    logger = MotorDataLogger()
    display = ConsoleDisplay()
    
    print("\n" + "="*75)
    print("   TORQUE CONTROL MODE")
    print("="*75)
    print("Controls:")
    print("  W: Increase torque (+0.1 Nm)")
    print("  S: Decrease torque (-0.1 Nm)")
    print("  SPACE: Set torque to 0")
    print("  R: Reset displacement")
    print("  P: Start/Stop plot")
    print("  L: Save data to CSV")
    print("  Q: Quit")
    print("="*75)
    
    input("\nPress Enter to start...")
    
    plotter = None
    plot_active = False
    
    # Initial display setup
    for _ in range(12):
        print()
    
    try:
        while True:
            # Keyboard controls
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
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
                break
            
            # Send control command
            controller.controlMIT(motor, 0, 0, 0, 0, TORQUE_COMMAND)
            time.sleep(0.01)
            
            # Get motor feedback
            position = motor.getPosition()
            velocity = motor.getVelocity()
            torque = motor.getTorque()
            
            # Calculate displacement
            if logger.initial_position is None:
                logger.initial_position = position
            displacement = position - logger.initial_position
            
            # Log and display
            logger.add_data(position, velocity, torque, TORQUE_COMMAND)
            display.display_torque_mode(position, velocity, torque, TORQUE_COMMAND, displacement)
            
            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\n\nKeyboard interrupt detected")
    
    finally:
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file(f"torque_mode_{int(time.time())}.csv")

# ============================================================================
# PD POSITION CONTROL MODE
# ============================================================================
def pd_position_control_mode(motor, controller):
    global KP, KD, TARGET_POSITION
    
    logger = MotorDataLogger()
    display = ConsoleDisplay()
    
    print("\n" + "="*75)
    print("   PD POSITION CONTROL MODE")
    print("="*75)
    print("Controls:")
    print("  Arrow Up/Down: Change target (±0.5 rad)")
    print("  W/S: Adjust KP (±0.5)")
    print("  A/D: Adjust KD (±0.05)")
    print("  SPACE: Reset target to 0")
    print("  R: Reset displacement")
    print("  P: Start/Stop plot")
    print("  L: Save data")
    print("  Q: Quit")
    print(f"\nInitial gains: KP={KP}, KD={KD}")
    print("="*75)
    
    input("\nPress Enter to start...")
    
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
                TARGET_POSITION = 0.0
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
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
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
            display.display_pd_mode(position, velocity, torque, displacement, TARGET_POSITION, KP, KD)
            
            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\n\nKeyboard interrupt detected")
    
    finally:
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file(f"pd_mode_{int(time.time())}.csv")

# ============================================================================
# VELOCITY CONTROL MODE
# ============================================================================
def velocity_control_mode(motor, controller):
    global KD, TARGET_VELOCITY
    
    logger = MotorDataLogger()
    display = ConsoleDisplay()
    
    print("\n" + "="*75)
    print("   VELOCITY CONTROL MODE")
    print("="*75)
    print("Controls:")
    print("  W/S: Adjust target velocity (±1.0 rad/s)")
    print("  A/D: Adjust KD (±0.05)")
    print("  SPACE: Stop (velocity = 0)")
    print("  R: Reset displacement")
    print("  P: Start/Stop plot")
    print("  L: Save data")
    print("  Q: Quit")
    print(f"\nInitial KD: {KD}")
    print("="*75)
    
    input("\nPress Enter to start...")
    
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
                time.sleep(0.5)
            elif keyboard.is_pressed('l'):
                logger.save_to_file()
                time.sleep(0.5)
            elif keyboard.is_pressed('q'):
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
            display.display_velocity_mode(position, velocity, torque, displacement, TARGET_VELOCITY, KD)
            
            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\n\nKeyboard interrupt detected")
    
    finally:
        if plot_active and plotter:
            plt.close('all')
        logger.save_to_file(f"velocity_mode_{int(time.time())}.csv")

# ============================================================================
# SAFE SHUTDOWN
# ============================================================================
def safe_shutdown(motor, controller, ser):
    print("\n\nStopping motor...")
    for i in range(10):
        controller.controlMIT(motor, 0, 0, 0, 0, 0)
        time.sleep(0.05)
    controller.disable(motor)
    ser.close()
    print("✓ Safe shutdown complete")

# ============================================================================
# MAIN MENU
# ============================================================================
def main_menu():
    print("\n" + "="*75)
    print("   DM6006 MOTOR CONTROL SYSTEM")
    print("="*75)
    print("1. Torque Control Mode")
    print("2. PD Position Control Mode")
    print("3. Velocity Control Mode")
    print("4. Exit")
    print("="*75)
    
    choice = input("\nSelect option (1-4): ")
    return choice

# ============================================================================
# MAIN EXECUTION
# ============================================================================
if __name__ == "__main__":
    motor = None
    controller = None
    ser = None
    
    try:
        print("\n" + "="*75)
        print("   INITIALIZING MOTOR SYSTEM")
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
                print("\nExiting...")
                break
            
            else:
                print("\n⚠️  Invalid choice. Please select 1-4.")
    
    except Exception as e:
        print(f"\n\n❌ Error occurred: {e}")
        import traceback
        traceback.print_exc()
    
    finally:
        if motor and controller and ser:
            safe_shutdown(motor, controller, ser)

print("\n" + "="*75)
print("   Program Terminated")
print("="*75)