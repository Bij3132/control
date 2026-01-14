import serial
import can
import struct
import time
import math
import asyncio
import os
import glob
from DM_CAN_Library import *
import pygame
from concurrent.futures import ThreadPoolExecutor

# =========================
# === PORT DETECTION ======
# =========================
def find_cybergear_port():
    """Auto-detect CyberGear USB port"""
    if os.path.exists("/dev/CyberGearUSB"):
        print(f"✓ Found CyberGear USB at: /dev/CyberGearUSB")
        return "/dev/CyberGearUSB"
    
    acm_ports = glob.glob("/dev/ttyACM*")
    if acm_ports:
        acm_ports.sort()
        print(f"✓ Found ACM ports: {acm_ports}")
        if len(acm_ports) > 1:
            print(f"→ Multiple ports found, using: {acm_ports[-1]} (last port)")
            return acm_ports[-1]
        else:
            print(f"→ Using: {acm_ports[0]}")
            return acm_ports[0]
    
    raise Exception("✗ No CyberGear USB port found. Please check connection.")

# =========================
# === HELPER FUNCTIONS ====
# =========================
def normalize_angle_deg(angle_deg):
    """Normalize any angle to [0, 360) degrees."""
    return angle_deg % 360

def closest_target(current_deg, targets):
    """Return the closest target to current_deg."""
    diffs = [(abs(normalize_angle_deg(current_deg - t)), t) for t in targets]
    return min(diffs, key=lambda x: x[0])[1]

# =========================
# === CYBERGEAR CLASS =====
# =========================
class CyberGearMotor:
    def __init__(self, interface='slcan', channel=None, bitrate=1000000):
        """Initialize CyberGear motor with USB-CAN adapter"""
        if channel is None:
            try:
                channel = find_cybergear_port()
            except Exception as e:
                print(e)
                raise
        
        try:
            self.bus = can.interface.Bus(
                channel=channel,
                interface=interface,
                bitrate=bitrate,
                ttyBaudrate=115200
            )
            print(f"✓ Connected to {interface}:{channel} at {bitrate} bps")
        except Exception as e:
            raise Exception(f"Failed to connect to CAN bus: {e}")
        
        self.master_id = 0x00FD
        self.last_positions = {}
        self.executor = ThreadPoolExecutor(max_workers=4)
        self.lock = asyncio.Lock()
    
    async def send_can_frame_async(self, cmd_id, motor_id, data, retry=3):
        """Send CAN frame asynchronously with retry logic"""
        can_id = (cmd_id << 24) | (self.master_id << 8) | motor_id
        msg = can.Message(
            arbitration_id=can_id,
            data=data,
            is_extended_id=True
        )
        
        loop = asyncio.get_event_loop()
        for attempt in range(retry):
            try:
                await loop.run_in_executor(self.executor, self.bus.send, msg)
                await asyncio.sleep(0.05)  # Increased delay for reliability
                return True
            except Exception as e:
                if attempt == retry - 1:
                    print(f"Error sending CAN frame to motor {motor_id}: {e}")
                    return False
                await asyncio.sleep(0.1)  # Longer retry delay
        return False
    
    async def clear_can_buffer_async(self):
        """Clear any pending CAN messages asynchronously"""
        loop = asyncio.get_event_loop()
        try:
            while True:
                msg = await loop.run_in_executor(
                    self.executor, 
                    lambda: self.bus.recv(timeout=0.01)
                )
                if msg is None:
                    break
        except:
            pass
    
    async def enable_motor_async(self, motor_id):
        """Enable motor asynchronously"""
        data = [0x00] * 8
        await self.send_can_frame_async(0x03, motor_id, data)
        await asyncio.sleep(0.3)
        print(f"  ✓ CyberGear Motor {motor_id} enabled")
    
    async def disable_motor_async(self, motor_id):
        """Disable motor asynchronously"""
        data = [0x00] * 8
        await self.send_can_frame_async(0x04, motor_id, data)
        await asyncio.sleep(0.3)
        print(f"  ✓ CyberGear Motor {motor_id} disabled")
    
    async def stop_motor_async(self, motor_id):
        """Stop motor immediately asynchronously"""
        data = [0x00] * 8
        await self.send_can_frame_async(0x00, motor_id, data)
        await asyncio.sleep(0.1)
        print(f"  ✓ CyberGear Motor {motor_id} stopped")
    
    async def reset_position_async(self, motor_id):
        """Reset position to zero asynchronously"""
        data = [0x01] + [0x00] * 7
        await self.send_can_frame_async(0x06, motor_id, data)
        async with self.lock:
            self.last_positions[motor_id] = 0.0
        await asyncio.sleep(0.3)
        print(f"  ✓ CyberGear Motor {motor_id} position reset")
    
    async def set_position_control_mode_async(self, motor_id):
        """Set motor to position control mode asynchronously"""
        data = [0x05, 0x70, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00]
        await self.send_can_frame_async(0x12, motor_id, data)
        await asyncio.sleep(0.2)
        print(f"  ✓ CyberGear Motor {motor_id} set to position control")
    
    async def set_limit_speed_async(self, motor_id, speed_rad_s):
        """Set speed limit asynchronously"""
        speed_bytes = struct.pack('<f', speed_rad_s)
        data = [0x17, 0x70, 0x00, 0x00] + list(speed_bytes)
        await self.send_can_frame_async(0x12, motor_id, data)
        await asyncio.sleep(0.05)
    
    async def set_limit_torque_async(self, motor_id, torque_nm):
        """Set torque limit asynchronously"""
        torque_bytes = struct.pack('<f', torque_nm)
        data = [0x18, 0x70, 0x00, 0x00] + list(torque_bytes)
        await self.send_can_frame_async(0x12, motor_id, data)
        await asyncio.sleep(0.05)
    
    async def move_to_degrees_async(self, motor_id, degrees, speed_rad_s=5.0, torque_nm=12.0):
        """Move motor to target position in degrees asynchronously"""
        radians = math.radians(degrees)
        
        # Check if position changed significantly
        should_send = True
        async with self.lock:
            if motor_id in self.last_positions:
                if abs(self.last_positions[motor_id] - radians) < 0.01:  # Increased threshold
                    should_send = False
        
        if not should_send:
            return True
        
        # Set limits and position with proper delays
        await self.set_limit_torque_async(motor_id, torque_nm)
        await asyncio.sleep(0.03)  # Small delay after torque
        await self.set_limit_speed_async(motor_id, speed_rad_s)
        await asyncio.sleep(0.03)  # Small delay after speed
        
        pos_bytes = struct.pack('<f', radians)
        data = [0x16, 0x70, 0x00, 0x00] + list(pos_bytes)
        success = await self.send_can_frame_async(0x12, motor_id, data)
        
        if success:
            async with self.lock:
                self.last_positions[motor_id] = radians
        else:
            print(f"  ⚠ Failed to move motor {motor_id}")
        
        await asyncio.sleep(0.03)
        return success
    
    async def move_motors_parallel_safe(self, motor_commands):
        """
        Move multiple motors in parallel with staggered start to avoid CAN collisions
        motor_commands: list of (motor_id, degrees, speed, torque) tuples
        """
        tasks = []
        
        # Stagger the start of each motor command by 20ms
        for i, (motor_id, degrees, speed, torque) in enumerate(motor_commands):
            async def delayed_move(mid, deg, spd, trq, delay):
                await asyncio.sleep(delay)
                return await self.move_to_degrees_async(mid, deg, spd, trq)
            
            tasks.append(delayed_move(motor_id, degrees, speed, torque, i * 0.02))
        
        # Execute all in parallel (but with staggered starts)
        results = await asyncio.gather(*tasks)
        return results
    
    def close(self):
        """Close CAN connection"""
        if hasattr(self, 'bus'):
            self.bus.shutdown()
            print("✓ CyberGear CAN connection closed")
        if hasattr(self, 'executor'):
            self.executor.shutdown(wait=True)

# =========================
# === DM MOTOR FUNCTIONS ==
# =========================
async def control_motor_vel(MotorCtrl, motor, speed):
    """Async wrapper for controlling a single motor velocity"""
    await asyncio.sleep(0)
    MotorCtrl.control_Vel(motor, speed)

async def control_all_dm_motors_forward_backward_async(MotorCtrl, motors, speed_fb):
    """Control all DM motors for forward/backward motion"""
    tasks = [
        control_motor_vel(MotorCtrl, motors[0], speed_fb),
        control_motor_vel(MotorCtrl, motors[1], speed_fb),
        control_motor_vel(MotorCtrl, motors[2], -speed_fb),
        control_motor_vel(MotorCtrl, motors[3], -speed_fb),
    ]
    await asyncio.gather(*tasks)

async def control_all_dm_motors_left_right_async(MotorCtrl, motors, speed_lr):
    """Control all DM motors for left/right motion"""
    tasks = [control_motor_vel(MotorCtrl, motor, speed_lr) for motor in motors]
    await asyncio.gather(*tasks)

async def stop_all_dm_motors_async(MotorCtrl, motors):
    """Stop all DM motors"""
    tasks = [control_motor_vel(MotorCtrl, motor, 0) for motor in motors]
    await asyncio.gather(*tasks)

async def control_dm_motors_to_target_async(MotorCtrl, motors, vel_commands):
    """Control all DM motors to target positions"""
    tasks = [
        control_motor_vel(MotorCtrl, motors[i], vel_commands[i])
        for i in range(len(motors))
    ]
    await asyncio.gather(*tasks)

# =========================
# === MAIN CONTROLLER =====
# =========================
class UnifiedMotorController:
    def __init__(self):
        # DM Motor setup
        self.dm_port = "/dev/DMmotorUSB"
        self.dm_ser = None
        self.dm_motor_ctrl = None
        self.dm_motors = []
        
        # CyberGear setup
        self.cybergear = None
        self.cybergear_ids = [1, 2, 3, 4]
        self.cybergear_forward = [1, 2]
        self.cybergear_reverse = [3, 4]
        
        # Joystick
        self.joystick = None
        
        # DM Motor positions
        self.dm_positions_motor1 = [340, 100, 220]
        self.dm_positions_motor2 = [320, 80, 200]
        self.dm_positions_motor3 = [320, 80, 200]
        self.dm_positions_motor4 = [35, 155, 275]
        self.dm_motor_positions = [
            self.dm_positions_motor1,
            self.dm_positions_motor2,
            self.dm_positions_motor3,
            self.dm_positions_motor4
        ]
        
        # Initial target positions (first button press always goes here)
        self.dm_initial_targets = [100, 80, 80, 155]  # M1, M2, M3, M4
        self.dm_first_press = True  # Flag for first button press
        
        # CyberGear positions
        self.cybergear_position = 0
        self.cybergear_min = 0
        self.cybergear_max = 45
        self.cybergear_increment = 15
        
        # Control parameters
        self.max_speed_dm = 6.0
        self.position_tolerance = 2.0
        self.max_velocity_dm = 5.0
        
        self.cybergear_speed = 2.0
        self.cybergear_torque = 12.0
        
        # Joystick deadzones
        self.deadzone_ry_low = -300
        self.deadzone_ry_high = 0
        self.deadzone_lx_low = -300
        self.deadzone_lx_high = 400
        
        # State tracking
        self.dm_moving_to_target = False
        self.dm_target_degrees = [0, 0, 0, 0]
        self.button_pressed_last = False
        self.last_hat0y = 0
        self.last_hat0x = 0
        self.last_cybergear_command_time = 0  # Rate limiting
        self.cybergear_command_delay = 0.5  # Minimum 500ms between commands
        
        # Independent motor pair positions
        self.cybergear_position_pair1 = 0  # Motors 1 & 3
        self.cybergear_position_pair2 = 0  # Motors 2 & 4
        
        # Motor enable state
        self.motors_enabled = False
        self.last_btn_tl = False
        self.last_btn_tr = False
        
    async def initialize_dm_motors(self):
        """Initialize DM motors (but don't enable yet)"""
        print("\n" + "="*60)
        print("INITIALIZING DM MOTORS")
        print("="*60)
        
        try:
            self.dm_ser = serial.Serial(self.dm_port, 921600, timeout=0.5)
            print(f"✓ Connected to DM motors at {self.dm_port}")
        except Exception as e:
            print(f"✗ Error connecting to DM motors: {e}")
            return False
        
        # Create motor objects
        Motor1 = Motor(DM_Motor_Type.DM6006, SlaveID=0x01, MasterID=0x11)
        Motor2 = Motor(DM_Motor_Type.DM6006, SlaveID=0x02, MasterID=0x12)
        Motor3 = Motor(DM_Motor_Type.DM6006, SlaveID=0x03, MasterID=0x13)
        Motor4 = Motor(DM_Motor_Type.DM6006, SlaveID=0x04, MasterID=0x14)
        
        self.dm_motors = [Motor1, Motor2, Motor3, Motor4]
        self.dm_motor_ctrl = MotorControl(self.dm_ser)
        
        # Add motors to controller
        for motor in self.dm_motors:
            self.dm_motor_ctrl.addMotor(motor)
        
        # Ensure all motors are disabled
        print("\nEnsuring DM motors are disabled...")
        for motor in self.dm_motors:
            try:
                self.dm_motor_ctrl.disable(motor)
                print(f"  ✓ DM Motor {motor.SlaveID} disabled")
            except Exception as e:
                print(f"  ✗ Error disabling DM Motor {motor.SlaveID}: {e}")
            time.sleep(0.1)
        
        # Set velocity mode (skip if method doesn't exist)
        print("\nSetting DM motors to velocity mode...")
        for motor in self.dm_motors:
            try:
                if hasattr(self.dm_motor_ctrl, 'control_Mode'):
                    self.dm_motor_ctrl.control_Mode(motor, DM_Control_Mode.DM_Velocity)
                    print(f"  ✓ DM Motor {motor.SlaveID} set to velocity mode")
                else:
                    print(f"  ⚠ DM Motor {motor.SlaveID} - control_Mode not available (skipping)")
            except Exception as e:
                print(f"  ✗ Error setting mode for DM Motor {motor.SlaveID}: {e}")
            time.sleep(0.1)
        
        print("\n✓ DM motors initialized (DISABLED - waiting for enable command)")
        return True
    
    async def initialize_cybergear_motors(self):
        """Initialize CyberGear motors (but don't enable yet)"""
        print("\n" + "="*60)
        print("INITIALIZING CYBERGEAR MOTORS")
        print("="*60)
        
        try:
            self.cybergear = CyberGearMotor(interface='slcan', channel=None)
        except Exception as e:
            print(f"✗ Error initializing CyberGear: {e}")
            return False
        
        print("\n✓ CyberGear motors initialized (DISABLED - waiting for enable command)")
        return True
    
    def initialize_joystick(self):
        """Initialize pygame joystick"""
        print("\n" + "="*60)
        print("INITIALIZING JOYSTICK")
        print("="*60)
        
        pygame.init()
        pygame.joystick.init()
        
        if pygame.joystick.get_count() == 0:
            print("✗ No joystick found!")
            return False
        
        self.joystick = pygame.joystick.Joystick(0)
        self.joystick.init()
        print(f"✓ Joystick detected: {self.joystick.get_name()}")
        return True
    
    async def enable_all_motors(self):
        """Enable all DM and CyberGear motors"""
        if self.motors_enabled:
            print("\n⚠ Motors already enabled")
            return
        
        print("\n" + "="*60)
        print("ENABLING ALL MOTORS")
        print("="*60)
        
        # Enable DM motors
        if self.dm_motor_ctrl and self.dm_motors:
            print("\nEnabling DM motors...")
            for motor in self.dm_motors:
                try:
                    self.dm_motor_ctrl.enable(motor)
                    print(f"  ✓ DM Motor {motor.SlaveID} enabled")
                except Exception as e:
                    print(f"  ✗ Error enabling DM Motor {motor.SlaveID}: {e}")
                time.sleep(0.1)
        
        # Enable CyberGear motors
        if self.cybergear:
            print("\nEnabling CyberGear motors...")
            await asyncio.gather(*[
                self.cybergear.enable_motor_async(mid) 
                for mid in self.cybergear_ids
            ])
            await asyncio.sleep(0.5)
            
            print("\nResetting CyberGear positions...")
            await asyncio.gather(*[
                self.cybergear.reset_position_async(mid) 
                for mid in self.cybergear_ids
            ])
            await asyncio.sleep(0.5)
            
            print("\nSetting CyberGear to position control mode...")
            await asyncio.gather(*[
                self.cybergear.set_position_control_mode_async(mid) 
                for mid in self.cybergear_ids
            ])
            await asyncio.sleep(0.5)
        
        self.motors_enabled = True
        print("\n" + "="*60)
        print("✓ ALL MOTORS ENABLED - READY FOR OPERATION")
        print("="*60 + "\n")
    
    async def disable_all_motors(self):
        """Disable all DM and CyberGear motors"""
        if not self.motors_enabled:
            print("\n⚠ Motors already disabled")
            return
        
        print("\n" + "="*60)
        print("DISABLING ALL MOTORS")
        print("="*60)
        
        # Stop DM motors first
        if self.dm_motor_ctrl and self.dm_motors:
            print("\nStopping DM motors...")
            await stop_all_dm_motors_async(self.dm_motor_ctrl, self.dm_motors)
            await asyncio.sleep(0.2)
            
            print("\nDisabling DM motors...")
            for motor in self.dm_motors:
                try:
                    self.dm_motor_ctrl.disable(motor)
                    print(f"  ✓ DM Motor {motor.SlaveID} disabled")
                except Exception as e:
                    print(f"  ✗ Error disabling DM Motor {motor.SlaveID}: {e}")
                time.sleep(0.1)
        
        # Stop CyberGear motors
        if self.cybergear:
            print("\nStopping CyberGear motors...")
            try:
                await asyncio.gather(*[
                    self.cybergear.stop_motor_async(mid) 
                    for mid in self.cybergear_ids
                ])
                await asyncio.sleep(0.5)
                
                print("\nDisabling CyberGear motors...")
                await asyncio.gather(*[
                    self.cybergear.disable_motor_async(mid) 
                    for mid in self.cybergear_ids
                ])
                await asyncio.sleep(0.5)
            except Exception as e:
                print(f"  ⚠ Error during CyberGear shutdown: {e}")
        
        self.motors_enabled = False
        print("\n" + "="*60)
        print("✓ ALL MOTORS DISABLED")
        print("="*60 + "\n")

    
    async def handle_dm_motors(self):
        """Handle DM motor control logic"""
        # Only process if motors are enabled
        if not self.motors_enabled:
            return
        
        self.dm_motor_ctrl.recv()
        
        # Read current positions
        current_degrees = [
            normalize_angle_deg(math.degrees(self.dm_motors[0].getPosition())),
            normalize_angle_deg(math.degrees(self.dm_motors[1].getPosition())),
            normalize_angle_deg(math.degrees(self.dm_motors[2].getPosition())),
            normalize_angle_deg(math.degrees(self.dm_motors[3].getPosition()))
        ]
        
        # Check button 0 (BTN_SOUTH) for position targeting
        button_pressed = self.joystick.get_button(0)
        
        if button_pressed and not self.button_pressed_last:
            # Button just pressed
            if self.dm_first_press:
                # First press: go to initial targets
                self.dm_target_degrees = self.dm_initial_targets.copy()
                self.dm_first_press = False
                print(f"\n[DM] First press - Moving to initial positions: M1={self.dm_target_degrees[0]}°, "
                      f"M2={self.dm_target_degrees[1]}°, M3={self.dm_target_degrees[2]}°, "
                      f"M4={self.dm_target_degrees[3]}°")
            else:
                # Subsequent presses: find closest target for each motor
                for i in range(4):
                    self.dm_target_degrees[i] = closest_target(
                        current_degrees[i], 
                        self.dm_motor_positions[i]
                    )
                print(f"\n[DM] Moving to closest targets: M1={self.dm_target_degrees[0]}°, "
                      f"M2={self.dm_target_degrees[1]}°, M3={self.dm_target_degrees[2]}°, "
                      f"M4={self.dm_target_degrees[3]}°")
            
            self.dm_moving_to_target = True
        
        self.button_pressed_last = button_pressed
        
        # Read joystick axes
        ry = self.joystick.get_axis(4)  # Right stick Y
        lx = self.joystick.get_axis(0)  # Left stick X
        abs_z = self.joystick.get_axis(2)   # ABS_Z (Left Trigger)
        abs_rz = self.joystick.get_axis(5)  # ABS_RZ (Right Trigger)
        
        ry_raw = int(ry * 32767)
        lx_raw = int(lx * 32767)
        abs_z_raw = int(abs_z * 32767)
        abs_rz_raw = int(abs_rz * 32767)
        
        # Check triggers first (highest priority)
        trigger_active = False
        trigger_speed = 0.0
        
        if abs_z_raw > 100:
            # Left trigger pressed - move forward
            trigger_active = True
            trigger_speed = 1.0  # Forward at speed 1.0
            print(f"\r[TRIGGER] ABS_Z active - Forward speed: {trigger_speed}", end='', flush=True)
        elif abs_rz_raw > 100:
            # Right trigger pressed - move backward
            trigger_active = True
            trigger_speed = -1.0  # Backward at speed -1.0
            print(f"\r[TRIGGER] ABS_RZ active - Backward speed: {trigger_speed}", end='', flush=True)
        
        # Calculate speeds from analog sticks (only if triggers not active)
        if self.deadzone_ry_low <= ry_raw <= self.deadzone_ry_high:
            speed_fb = 0.0
        elif ry_raw < self.deadzone_ry_low:
            speed_fb = (ry_raw / -32800.0) * self.max_speed_dm
        else:
            speed_fb = -(ry_raw / 32800.0) * self.max_speed_dm
        
        if self.deadzone_lx_low <= lx_raw <= self.deadzone_lx_high:
            speed_lr = 0.0
        elif lx_raw < self.deadzone_lx_low:
            speed_lr = -(lx_raw / -32800.0) * self.max_speed_dm
        else:
            speed_lr = (lx_raw / 32800.0) * self.max_speed_dm
        
        # Priority: Triggers > Position targeting > Manual control
        if trigger_active:
            # Triggers override everything - move all motors forward/backward
            await control_all_dm_motors_forward_backward_async(
                self.dm_motor_ctrl, self.dm_motors, trigger_speed
            )
        
        elif self.dm_moving_to_target:
            vel_commands = []
            all_at_target = True
            
            for i, motor in enumerate(self.dm_motors):
                error_deg = normalize_angle_deg(self.dm_target_degrees[i] - current_degrees[i])
                if error_deg > 180:
                    error_deg -= 360
                
                kp = 0.02
                vel_cmd = max(-self.max_velocity_dm, min(self.max_velocity_dm, kp * error_deg))
                
                if abs(error_deg) <= self.position_tolerance:
                    vel_cmd = 0
                else:
                    all_at_target = False
                
                vel_commands.append(vel_cmd)
            
            await control_dm_motors_to_target_async(
                self.dm_motor_ctrl, 
                self.dm_motors, 
                vel_commands
            )
            
            if all_at_target:
                self.dm_moving_to_target = False
                print("[DM] All motors reached targets")
        
        elif abs(speed_fb) > 0.01 or abs(speed_lr) > 0.01:
            tasks = []
            if abs(speed_fb) > 0.01:
                tasks.append(control_all_dm_motors_forward_backward_async(
                    self.dm_motor_ctrl, self.dm_motors, speed_fb
                ))
            if abs(speed_lr) > 0.01:
                tasks.append(control_all_dm_motors_left_right_async(
                    self.dm_motor_ctrl, self.dm_motors, speed_lr
                ))
            if tasks:
                await asyncio.gather(*tasks)
        else:
            await stop_all_dm_motors_async(self.dm_motor_ctrl, self.dm_motors)
    
    async def handle_cybergear_motors(self):
        """Handle CyberGear motor control with D-pad and button combinations"""
        # Only process if motors are enabled
        if not self.motors_enabled:
            return
        
        # Rate limiting - don't send commands too frequently
        current_time = time.time()
        if current_time - self.last_cybergear_command_time < self.cybergear_command_delay:
            return  # Skip this cycle
        
        # Get D-pad state using hat
        hat0y = 0
        hat0x = 0
        
        # Check if controller has a hat (D-pad)
        if self.joystick.get_numhats() > 0:
            hat = self.joystick.get_hat(0)  # Returns (x, y) tuple
            hat0x = hat[0]  # -1 (left), 0 (center), 1 (right)
            hat0y = hat[1]  # -1 (down), 0 (center), 1 (up)
        
        # Get button states
        btn_north = self.joystick.get_button(3)  # BTN_NORTH (Y button)
        btn_east = self.joystick.get_button(2)   # BTN_EAST (B button)
        
        # Only process if hat state changed
        if hat0y == self.last_hat0y and hat0x == self.last_hat0x:
            return
        
        command_sent = False
        
        # ==================================================================
        # COMBINATION CONTROLS - Motors 1 & 3 (BTN_NORTH + D-pad Y)
        # ==================================================================
        if btn_north and hat0y != 0 and hat0y != self.last_hat0y:
            # BTN_NORTH pressed with D-pad Y movement
            
            if hat0y == -1:  # DOWN - move forward (increase angle)
                new_position = self.cybergear_position_pair1 + self.cybergear_increment
                if new_position <= self.cybergear_max:
                    self.cybergear_position_pair1 = new_position
                    print(f"\n[CyberGear] BTN_NORTH + D-PAD DOWN: Motors 1&3 to {self.cybergear_position_pair1}°")
                    
                    await self.cybergear.clear_can_buffer_async()
                    
                    commands = [
                        (1, self.cybergear_position_pair1, self.cybergear_speed, self.cybergear_torque),
                        (3, -self.cybergear_position_pair1, self.cybergear_speed, self.cybergear_torque)
                    ]
                    
                    results = await self.cybergear.move_motors_parallel_safe(commands)
                    
                    failed = [cmd[0] for i, cmd in enumerate(commands) if not results[i]]
                    if failed:
                        print(f"  ⚠ Motors {failed} failed to respond")
                    
                    command_sent = True
                else:
                    print(f"\n[CyberGear] Motors 1&3 already at maximum ({self.cybergear_max}°)")
            
            elif hat0y == 1:  # UP - move backward (decrease angle)
                new_position = self.cybergear_position_pair1 - self.cybergear_increment
                if new_position >= self.cybergear_min:
                    self.cybergear_position_pair1 = new_position
                    print(f"\n[CyberGear] BTN_NORTH + D-PAD UP: Motors 1&3 to {self.cybergear_position_pair1}°")
                    
                    await self.cybergear.clear_can_buffer_async()
                    
                    commands = [
                        (1, self.cybergear_position_pair1, self.cybergear_speed, self.cybergear_torque),
                        (3, -self.cybergear_position_pair1, self.cybergear_speed, self.cybergear_torque)
                    ]
                    
                    results = await self.cybergear.move_motors_parallel_safe(commands)
                    
                    failed = [cmd[0] for i, cmd in enumerate(commands) if not results[i]]
                    if failed:
                        print(f"  ⚠ Motors {failed} failed to respond")
                    
                    command_sent = True
                else:
                    print(f"\n[CyberGear] Motors 1&3 already at minimum ({self.cybergear_min}°)")
        
        # ==================================================================
        # COMBINATION CONTROLS - Motors 2 & 4 (BTN_EAST + D-pad X)
        # ==================================================================
        elif btn_east and hat0x != 0 and hat0x != self.last_hat0x:
            # BTN_EAST pressed with D-pad X movement
            
            if hat0x == -1:  # LEFT - move forward (increase angle)
                new_position = self.cybergear_position_pair2 + self.cybergear_increment
                if new_position <= self.cybergear_max:
                    self.cybergear_position_pair2 = new_position
                    print(f"\n[CyberGear] BTN_EAST + D-PAD LEFT: Motors 2&4 to {self.cybergear_position_pair2}°")
                    
                    await self.cybergear.clear_can_buffer_async()
                    
                    commands = [
                        (2, self.cybergear_position_pair2, self.cybergear_speed, self.cybergear_torque),
                        (4, -self.cybergear_position_pair2, self.cybergear_speed, self.cybergear_torque)
                    ]
                    
                    results = await self.cybergear.move_motors_parallel_safe(commands)
                    
                    failed = [cmd[0] for i, cmd in enumerate(commands) if not results[i]]
                    if failed:
                        print(f"  ⚠ Motors {failed} failed to respond")
                    
                    command_sent = True
                else:
                    print(f"\n[CyberGear] Motors 2&4 already at maximum ({self.cybergear_max}°)")
            
            elif hat0x == 1:  # RIGHT - move backward (decrease angle)
                new_position = self.cybergear_position_pair2 - self.cybergear_increment
                if new_position >= self.cybergear_min:
                    self.cybergear_position_pair2 = new_position
                    print(f"\n[CyberGear] BTN_EAST + D-PAD RIGHT: Motors 2&4 to {self.cybergear_position_pair2}°")
                    
                    await self.cybergear.clear_can_buffer_async()
                    
                    commands = [
                        (2, self.cybergear_position_pair2, self.cybergear_speed, self.cybergear_torque),
                        (4, -self.cybergear_position_pair2, self.cybergear_speed, self.cybergear_torque)
                    ]
                    
                    results = await self.cybergear.move_motors_parallel_safe(commands)
                    
                    failed = [cmd[0] for i, cmd in enumerate(commands) if not results[i]]
                    if failed:
                        print(f"  ⚠ Motors {failed} failed to respond")
                    
                    command_sent = True
                else:
                    print(f"\n[CyberGear] Motors 2&4 already at minimum ({self.cybergear_min}°)")
        
        # ==================================================================
        # NORMAL D-PAD CONTROLS - All 4 motors (when no button pressed)
        # ==================================================================
        elif not btn_north and not btn_east:
            # No button pressed - normal all-motor control
            
            # UP pressed (pygame hat returns 1 for up)
            if hat0y == 1 and self.last_hat0y != 1:
                new_position = self.cybergear_position + self.cybergear_increment
                if new_position <= self.cybergear_max:
                    self.cybergear_position = new_position
                    # Also update pair positions to stay in sync
                    self.cybergear_position_pair1 = new_position
                    self.cybergear_position_pair2 = new_position
                    
                    print(f"\n[CyberGear] D-PAD UP: All motors to {self.cybergear_position}°")
                    
                    await self.cybergear.clear_can_buffer_async()
                    
                    commands = []
                    for motor_id in self.cybergear_forward:
                        commands.append((motor_id, self.cybergear_position, 
                                       self.cybergear_speed, self.cybergear_torque))
                    for motor_id in self.cybergear_reverse:
                        commands.append((motor_id, -self.cybergear_position, 
                                       self.cybergear_speed, self.cybergear_torque))
                    
                    results = await self.cybergear.move_motors_parallel_safe(commands)
                    
                    failed = [cmd[0] for i, cmd in enumerate(commands) if not results[i]]
                    if failed:
                        print(f"  ⚠ Motors {failed} failed to respond")
                    
                    command_sent = True
                else:
                    print(f"\n[CyberGear] Already at maximum ({self.cybergear_max}°)")
            
            # DOWN pressed (pygame hat returns -1 for down)
            elif hat0y == -1 and self.last_hat0y != -1:
                new_position = self.cybergear_position - self.cybergear_increment
                if new_position >= self.cybergear_min:
                    self.cybergear_position = new_position
                    # Also update pair positions to stay in sync
                    self.cybergear_position_pair1 = new_position
                    self.cybergear_position_pair2 = new_position
                    
                    print(f"\n[CyberGear] D-PAD DOWN: All motors to {self.cybergear_position}°")
                    
                    await self.cybergear.clear_can_buffer_async()
                    
                    commands = []
                    for motor_id in self.cybergear_forward:
                        commands.append((motor_id, self.cybergear_position, 
                                       self.cybergear_speed, self.cybergear_torque))
                    for motor_id in self.cybergear_reverse:
                        commands.append((motor_id, -self.cybergear_position, 
                                       self.cybergear_speed, self.cybergear_torque))
                    
                    results = await self.cybergear.move_motors_parallel_safe(commands)
                    
                    failed = [cmd[0] for i, cmd in enumerate(commands) if not results[i]]
                    if failed:
                        print(f"  ⚠ Motors {failed} failed to respond")
                    
                    command_sent = True
                else:
                    print(f"\n[CyberGear] Already at minimum ({self.cybergear_min}°)")
            
            # LEFT pressed - jump to max
            if hat0x == -1 and self.last_hat0x != -1:
                if self.cybergear_position != self.cybergear_max:
                    self.cybergear_position = self.cybergear_max
                    self.cybergear_position_pair1 = self.cybergear_max
                    self.cybergear_position_pair2 = self.cybergear_max
                    
                    print(f"\n[CyberGear] D-PAD LEFT: Jumping to {self.cybergear_max}°")
                    
                    await self.cybergear.clear_can_buffer_async()
                    
                    commands = []
                    for motor_id in self.cybergear_forward:
                        commands.append((motor_id, self.cybergear_position, 
                                       self.cybergear_speed, self.cybergear_torque))
                    for motor_id in self.cybergear_reverse:
                        commands.append((motor_id, -self.cybergear_position, 
                                       self.cybergear_speed, self.cybergear_torque))
                    
                    results = await self.cybergear.move_motors_parallel_safe(commands)
                    
                    failed = [cmd[0] for i, cmd in enumerate(commands) if not results[i]]
                    if failed:
                        print(f"  ⚠ Motors {failed} failed to respond")
                    
                    command_sent = True
            
            # RIGHT pressed - return to neutral
            elif hat0x == 1 and self.last_hat0x != 1:
                if self.cybergear_position != self.cybergear_min:
                    self.cybergear_position = self.cybergear_min
                    self.cybergear_position_pair1 = self.cybergear_min
                    self.cybergear_position_pair2 = self.cybergear_min
                    
                    print(f"\n[CyberGear] D-PAD RIGHT: Returning to neutral (0°)")
                    
                    await self.cybergear.clear_can_buffer_async()
                    
                    commands = []
                    for motor_id in self.cybergear_ids:
                        commands.append((motor_id, 0, 
                                       self.cybergear_speed, self.cybergear_torque))
                    
                    results = await self.cybergear.move_motors_parallel_safe(commands)
                    
                    failed = [cmd[0] for i, cmd in enumerate(commands) if not results[i]]
                    if failed:
                        print(f"  ⚠ Motors {failed} failed to respond")
                    
                    command_sent = True
        
        # Update state
        self.last_hat0y = hat0y
        self.last_hat0x = hat0x
        
        # Update command time if command was sent
        if command_sent:
            self.last_cybergear_command_time = current_time
    
    async def handle_enable_disable_buttons(self):
        """Handle enable/disable button combinations"""
        # Get button states
        btn_north = self.joystick.get_button(2)  # BTN_NORTH (Y button)
        btn_tl = self.joystick.get_button(4)     # BTN_TL (Left Bumper)
        btn_tr = self.joystick.get_button(5)     # BTN_TR (Right Bumper)
        
        # BTN_NORTH + BTN_TL = ENABLE ALL MOTORS
        if btn_north and btn_tl and not self.last_btn_tl:
            await self.enable_all_motors()
        
        # BTN_NORTH + BTN_TR = DISABLE ALL MOTORS
        elif btn_north and btn_tr and not self.last_btn_tr:
            await self.disable_all_motors()
        
        # Update button states
        self.last_btn_tl = btn_tl
        self.last_btn_tr = btn_tr
    
    async def run(self):
        """Main control loop"""
        print("\n" + "="*60)
        print("UNIFIED MOTOR CONTROL - WAITING FOR ENABLE")
        print("="*60)
        print("\nMOTOR ENABLE/DISABLE:")
        print("  BTN_NORTH + BTN_TL (Y + Left Bumper)  : ENABLE all motors")
        print("  BTN_NORTH + BTN_TR (Y + Right Bumper) : DISABLE all motors")
        print("\nDM MOTOR CONTROLS (when enabled):")
        print("  BTN_SOUTH (Button 0)  : Move to target positions")
        print("  Right Stick Y-axis    : Forward/Backward (variable)")
        print("  Left Stick X-axis     : Left/Right strafe (variable)")
        print("  ABS_Z (Left Trigger)  : Forward at speed 1.0")
        print("  ABS_RZ (Right Trigger): Backward at speed 1.0")
        print("\nCYBERGEAR CONTROLS (when enabled):")
        print("  D-PAD UP/DOWN         : All motors ±15°")
        print("  D-PAD LEFT/RIGHT      : All motors jump to 45°/0°")
        print("\nCYBERGEAR INDEPENDENT PAIRS (when enabled):")
        print("  BTN_NORTH + D-PAD DOWN: Motors 1&3 +15° (max 45°)")
        print("  BTN_NORTH + D-PAD UP  : Motors 1&3 -15° (min 0°)")
        print("  BTN_EAST + D-PAD LEFT : Motors 2&4 +15° (max 45°)")
        print("  BTN_EAST + D-PAD RIGHT: Motors 2&4 -15° (min 0°)")
        print("\n  Press Ctrl+C to exit")
        print("="*60)
        print("\n⚠ MOTORS DISABLED - Press BTN_NORTH + BTN_TL to enable\n")
        
        dt = 0.01
        next_loop_time = time.perf_counter() + dt
        
        try:
            while True:
                pygame.event.pump()
                
                # Always check enable/disable buttons
                await self.handle_enable_disable_buttons()
                
                # Only handle motor controls if enabled
                if self.motors_enabled:
                    await asyncio.gather(
                        self.handle_dm_motors(),
                        self.handle_cybergear_motors()
                    )
                
                # Maintain loop timing
                sleep_time = next_loop_time - time.perf_counter()
                if sleep_time > 0:
                    await asyncio.sleep(sleep_time)
                next_loop_time += dt
        
        except KeyboardInterrupt:
            print("\n\n⚠ Shutdown initiated by user")
    
    async def shutdown(self):
        """Shutdown all motors safely"""
        print("\n" + "="*60)
        print("SHUTDOWN SEQUENCE")
        print("="*60)
        
        # Stop DM motors
        if self.dm_motor_ctrl and self.dm_motors:
            print("\nStopping DM motors...")
            await stop_all_dm_motors_async(self.dm_motor_ctrl, self.dm_motors)
            await asyncio.sleep(0.2)
            
            print("\nDisabling DM motors...")
            for motor in self.dm_motors:
                try:
                    self.dm_motor_ctrl.disable(motor)
                    print(f"  ✓ DM Motor {motor.SlaveID} disabled")
                except Exception as e:
                    print(f"  ✗ Error: {e}")
            
            if self.dm_ser:
                self.dm_ser.close()
                print("✓ DM serial port closed")
        
        # Stop CyberGear motors
        if self.cybergear:
            print("\nStopping CyberGear motors...")
            try:
                # First stop all motors
                await asyncio.gather(*[
                    self.cybergear.stop_motor_async(mid) 
                    for mid in self.cybergear_ids
                ])
                await asyncio.sleep(0.5)
                
                print("\nDisabling CyberGear motors...")
                # Then disable them
                await asyncio.gather(*[
                    self.cybergear.disable_motor_async(mid) 
                    for mid in self.cybergear_ids
                ])
                await asyncio.sleep(0.5)
                
                self.cybergear.close()
            except Exception as e:
                print(f"  ⚠ Error during CyberGear shutdown: {e}")
                # Force close anyway
                try:
                    self.cybergear.close()
                except:
                    pass
        
        # Close joystick
        if self.joystick:
            pygame.quit()
            print("✓ Joystick closed")
        
        print("\n✓ Shutdown completed successfully")
        print("="*60)

# =========================
# === MAIN ENTRY POINT ====
# =========================
async def main():
    controller = UnifiedMotorController()
    
    try:
        # Initialize all systems
        joystick_ok = controller.initialize_joystick()
        if not joystick_ok:
            return
        
        dm_ok = await controller.initialize_dm_motors()
        cybergear_ok = await controller.initialize_cybergear_motors()
        
        if not dm_ok and not cybergear_ok:
            print("\n✗ Failed to initialize any motors")
            return
        
        if not dm_ok:
            print("\n⚠ Warning: DM motors not available")
        if not cybergear_ok:
            print("\n⚠ Warning: CyberGear motors not available")
        
        # Run main control loop
        await controller.run()
    
    except Exception as e:
        print(f"\n✗ Error: {e}")
        import traceback
        traceback.print_exc()
    
    finally:
        await controller.shutdown()

if __name__ == "__main__":
    asyncio.run(main())
