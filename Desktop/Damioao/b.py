import serial
import time
from DM_CAN import *
import numpy as np
import os
from datetime import datetime
import pygame

# =============================================================================
# CONFIGURATION
# =============================================================================
SERIAL_PORT = 'COM9'

# Motor configurations: [ID, CAN_HOST_ID]
MOTORS_CONFIG = [
    (0x01, 0x11),  # Motor 1
    (0x02, 0x12),  # Motor 2
    (0x03, 0x13),  # Motor 3
    (0x04, 0x14),  # Motor 4
]

KD = 1.0
TARGET_VELOCITY = 0.0
VELOCITY_STEP = 1.0
KD_STEP = 0.1
MAX_VELOCITY = 20.0

DATA_DIR = "motor_test_data"
os.makedirs(DATA_DIR, exist_ok=True)

# Control modes
MODE_ALL = 0      # All motors same velocity
MODE_TROT = 1     # Diagonal pairs (1+4, 2+3)

# =============================================================================
# CUSTOM MOTOR CONTROL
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
                can_host_id = frame[1]
                
                # Find motor by CAN host ID
                motor_id = None
                for mid, hid in MOTORS_CONFIG:
                    if hid == can_host_id:
                        motor_id = mid
                        break
                
                if motor_id and motor_id in self.motors_map:
                    m = frame[8:16]
                    q = (m[0] << 8) | m[1]
                    dq = (m[2] << 4) | (m[3] >> 4)
                    tau = ((m[3] & 0xF) << 8) | m[4]

                    pos = uint_to_float(q, -12.5, 12.5, 16)
                    vel = uint_to_float(dq, -45.0, 45.0, 12)
                    tor = uint_to_float(tau, -20.0, 20.0, 12)

                    self.motors_map[motor_id].recv_data(pos, vel, tor)
                
                i += 16
            else:
                i += 1

        self.data_save = data_recv[i:]

# =============================================================================
# LOGGER
# =============================================================================
class MotorLogger:
    def __init__(self, num_motors):
        self.num_motors = num_motors
        self.t = []
        self.data = {i: {'p': [], 'v': [], 'tau': []} for i in range(num_motors)}
        self.start = time.time()

    def log(self, motors):
        current_time = time.time() - self.start
        self.t.append(current_time)
        
        for i, motor in enumerate(motors):
            self.data[i]['p'].append(motor.getPosition())
            self.data[i]['v'].append(motor.getVelocity())
            self.data[i]['tau'].append(motor.getTorque())

    def save(self):
        fname = f"quad_velocity_test_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = os.path.join(DATA_DIR, fname)
        
        # Build header
        header = "time," + ",".join([f"m{i+1}_pos,m{i+1}_vel,m{i+1}_torque" 
                                      for i in range(self.num_motors)])
        
        # Build data matrix
        data_matrix = [self.t]
        for i in range(self.num_motors):
            data_matrix.extend([
                self.data[i]['p'],
                self.data[i]['v'],
                self.data[i]['tau']
            ])
        
        np.savetxt(
            path,
            np.column_stack(data_matrix),
            delimiter=',',
            header=header,
            comments=''
        )
        print(f"\n✓ Data saved: {path}")

# =============================================================================
# F710 INPUT WITH EDGE DETECTION
# =============================================================================
class F710Input:
    def __init__(self):
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            raise RuntimeError("No joystick detected")

        self.js = pygame.joystick.Joystick(0)
        self.js.init()

        self.prev = {
            "UP": False,
            "DOWN": False,
            "LB": False,
            "RB": False,
            "A": False,
            "X": False,
            "Y": False,
            "BACK": False
        }

    def pressed(self, name, current):
        edge = current and not self.prev[name]
        self.prev[name] = current
        return edge

    def read(self):
        pygame.event.pump()

        axis = -self.js.get_axis(1)
        up = axis > 0.7
        down = axis < -0.7

        lb = self.js.get_button(4)
        rb = self.js.get_button(5)
        a = self.js.get_button(0)
        x = self.js.get_button(2)
        y = self.js.get_button(3)
        back = self.js.get_button(6)

        return {
            "UP": self.pressed("UP", up),
            "DOWN": self.pressed("DOWN", down),
            "LB": self.pressed("LB", lb),
            "RB": self.pressed("RB", rb),
            "A": self.pressed("A", a),
            "X": self.pressed("X", x),
            "Y": self.pressed("Y", y),
            "BACK": self.pressed("BACK", back)
        }

# =============================================================================
# INITIALIZE MOTORS
# =============================================================================
def initialize_motors():
    motors = []
    ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.1)
    ctrl = CustomMotorControl(ser)
    
    # Create and add all motors
    for motor_id, can_host_id in MOTORS_CONFIG:
        motor = Motor(DM_Motor_Type.DM6006, motor_id, can_host_id)
        ctrl.addMotor(motor)
        motors.append(motor)
    
    # Switch all to MIT mode
    for motor in motors:
        ctrl.switchControlMode(motor, Control_Type.MIT)
        time.sleep(0.2)
    
    # Enable all motors
    for motor in motors:
        ctrl.enable(motor)
        time.sleep(0.2)
    
    print(f"\n✓ Initialized {len(motors)} motors")
    return motors, ctrl, ser

# =============================================================================
# VELOCITY CONTROL
# =============================================================================
def velocity_control(motors, controller):
    global KD, TARGET_VELOCITY

    joy = F710Input()
    logger = MotorLogger(len(motors))
    initial_positions = [motor.getPosition() for motor in motors]
    
    # Let user choose control mode at startup
    print("\n=== 4-MOTOR VELOCITY CONTROL ===")
    print("\nChoose Control Mode:")
    print("1 - ALL mode (synchronous - all motors same direction)")
    print("2 - TROT mode (diagonal pairs - M1+M4 vs M2+M3)")
    
    while True:
        choice = input("\nEnter mode (1 or 2): ").strip()
        if choice == "1":
            control_mode = MODE_ALL
            print("✓ Selected: ALL mode (synchronous)")
            break
        elif choice == "2":
            control_mode = MODE_TROT
            print("✓ Selected: TROT mode (diagonal pairs)")
            break
        else:
            print("Invalid choice. Please enter 1 or 2.")
    
    print("\nControls:")
    print("UP / DOWN  : Speed ±1")
    print("LB / RB    : KD ±0.1")
    print("A          : Stop all")
    print("X          : Switch to ALL mode")
    print("Y          : Switch to TROT mode")
    print("BACK       : Quit\n")
    input("Press Enter to start...")

    try:
        while True:
            ev = joy.read()

            # Velocity control
            if ev["UP"]:
                TARGET_VELOCITY = min(TARGET_VELOCITY + VELOCITY_STEP, MAX_VELOCITY)
            if ev["DOWN"]:
                TARGET_VELOCITY = max(TARGET_VELOCITY - VELOCITY_STEP, -MAX_VELOCITY)

            # KD control
            if ev["LB"]:
                KD = max(0.0, KD - KD_STEP)
            if ev["RB"]:
                KD += KD_STEP

            # Stop
            if ev["A"]:
                TARGET_VELOCITY = 0.0

            # Mode switching
            if ev["X"]:
                control_mode = MODE_ALL
                print("\n>>> MODE: ALL (Synchronous)")
            if ev["Y"]:
                control_mode = MODE_TROT
                print("\n>>> MODE: TROT (Diagonal Pairs)")

            # Exit
            if ev["BACK"]:
                break

            # Apply control based on mode
            if control_mode == MODE_ALL:
                # All motors same velocity
                for motor in motors:
                    controller.controlMIT(motor, 0, KD, 0, TARGET_VELOCITY, 0)
            
            elif control_mode == MODE_TROT:
                # Diagonal pairs: M1+M4 together, M2+M3 together (alternating)
                # M1 (idx 0) and M4 (idx 3) get TARGET_VELOCITY
                # M2 (idx 1) and M3 (idx 2) get -TARGET_VELOCITY
                velocities = [TARGET_VELOCITY, -TARGET_VELOCITY, -TARGET_VELOCITY, TARGET_VELOCITY]
                for motor, vel in zip(motors, velocities):
                    controller.controlMIT(motor, 0, KD, 0, vel, 0)

            # Log data
            logger.log(motors)

            # Display status (convert rad to degrees)
            mode_str = "ALL" if control_mode == MODE_ALL else "TROT"
            status_lines = [f"Mode:{mode_str:4s} Target:{TARGET_VELOCITY:+6.2f} KD:{KD:4.2f}"]
            
            for i, (motor, init_pos) in enumerate(zip(motors, initial_positions)):
                p_rad = motor.getPosition()
                v = motor.getVelocity()
                t = motor.getTorque()
                
                # Convert to degrees
                p_deg = np.degrees(p_rad)
                disp_deg = np.degrees(p_rad - init_pos)
                
                status_lines.append(
                    f"M{i+1}: P:{p_deg:7.1f}° Δ:{disp_deg:+7.1f}° V:{v:+6.2f} τ:{t:+6.2f}"
                )
            
            # Clear and print all lines
            print("\r" + " " * 120 + "\r", end="")  # Clear line
            print("\n".join(status_lines), end="")
            print("\033[F" * len(status_lines), end="")  # Move cursor back up

            time.sleep(0.02)

    finally:
        # Emergency stop
        for _ in range(10):
            for motor in motors:
                controller.controlMIT(motor, 0, 0, 0, 0, 0)
            time.sleep(0.05)
        
        print("\n" * (len(motors) + 1))  # Clear status display
        logger.save()

# =============================================================================
# SHUTDOWN
# =============================================================================
def shutdown(motors, controller, ser):
    for motor in motors:
        controller.disable(motor)
        time.sleep(0.1)
    ser.close()
    print("\n✓ Shutdown complete")

# =============================================================================
# MAIN
# =============================================================================
if __name__ == "__main__":
    motors, controller, ser = initialize_motors()
    try:
        velocity_control(motors, controller)
    finally:
        shutdown(motors, controller, ser)