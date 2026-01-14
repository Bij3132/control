"""CyberGear motor hardware interface and control logic"""

import asyncio
import time
from typing import Optional
from utils.math import deg_to_rad
from config.constants import (
    CYBERGEAR_IDS,
    CYBERGEAR_FORWARD_PAIR,
    CYBERGEAR_REVERSE_PAIR,
    CYBERGEAR_DEFAULT_SPEED,
    CYBERGEAR_DEFAULT_TORQUE,
    CYBERGEAR_STEP_DEG,
    CYBERGEAR_MIN_DEG,
    CYBERGEAR_MAX_DEG,
    CYBERGEAR_COMMAND_MIN_GAP,
    BTN_Y,
    BTN_EAST
)


class CyberGearMotor:
    """Low-level hardware interface for CyberGear motors"""
    
    def __init__(self):
        """Initialize CyberGear motor interface"""
        self.connected = False
        self.enabled_motors = set()
        # TODO: Initialize actual hardware connection here
    
    async def connect(self) -> bool:
        """Connect to CyberGear hardware"""
        try:
            # TODO: Replace with actual CyberGear connection code
            self.connected = True
            print("CyberGear connected")
            return True
        except Exception as e:
            print(f"Failed to connect to CyberGear: {e}")
            self.connected = False
            return False
    
    async def disconnect(self) -> bool:
        """Disconnect from CyberGear hardware"""
        try:
            # TODO: Replace with actual disconnect code
            self.connected = False
            print("CyberGear disconnected")
            return True
        except Exception as e:
            print(f"Failed to disconnect from CyberGear: {e}")
            return False
    
    async def enable_motor(self, motor_id: int) -> bool:
        """Enable a specific motor"""
        try:
            # TODO: Replace with actual enable command
            self.enabled_motors.add(motor_id)
            print(f"CyberGear Motor {motor_id} enabled")
            return True
        except Exception as e:
            print(f"Failed to enable motor {motor_id}: {e}")
            return False
    
    async def disable_motor(self, motor_id: int) -> bool:
        """Disable a specific motor"""
        try:
            # TODO: Replace with actual disable command
            self.enabled_motors.discard(motor_id)
            print(f"CyberGear Motor {motor_id} disabled")
            return True
        except Exception as e:
            print(f"Failed to disable motor {motor_id}: {e}")
            return False
    
    async def reset_position(self, motor_id: int) -> bool:
        """Reset motor position to zero"""
        try:
            # TODO: Replace with actual reset command
            print(f"CyberGear Motor {motor_id} position reset to 0")
            return True
        except Exception as e:
            print(f"Failed to reset motor {motor_id}: {e}")
            return False
    
    async def set_position_control_mode(self, motor_id: int) -> bool:
        """Set motor to position control mode"""
        try:
            # TODO: Replace with actual mode setting command
            print(f"CyberGear Motor {motor_id} set to position control mode")
            return True
        except Exception as e:
            print(f"Failed to set motor {motor_id} to position control: {e}")
            return False
    
    async def move_to_radians(self, motor_id: int, radians: float, 
                             speed: float = 1.0, torque: float = 1.0) -> bool:
        """Move motor to specified position in radians"""
        try:
            # TODO: Replace with actual movement command
            print(f"CyberGear Motor {motor_id} → {radians:.2f} rad (speed: {speed}, torque: {torque})")
            await asyncio.sleep(0.05)
            return True
        except Exception as e:
            print(f"Failed to move motor {motor_id}: {e}")
            return False
    
    async def stop_motor(self, motor_id: int) -> bool:
        """Stop a motor immediately"""
        try:
            # TODO: Replace with actual stop command
            print(f"CyberGear Motor {motor_id} stopped")
            return True
        except Exception as e:
            print(f"Failed to stop motor {motor_id}: {e}")
            return False


class CyberGearControlLogic:
    """Higher-level patterns and movement logic for CyberGear motors"""

    def __init__(self, hardware: CyberGearMotor):
        self.hw = hardware
        self.current_global_pos_deg = 0.0
        self.pair1_pos_deg = 0.0      # motors 1 & 3
        self.pair2_pos_deg = 0.0      # motors 2 & 4
        self.last_command_time = 0.0

    async def enable_all(self) -> bool:
        try:
            await self.hw.connect()

            # Enable all
            tasks = [self.hw.enable_motor(mid) for mid in CYBERGEAR_IDS]
            await asyncio.gather(*tasks)

            await asyncio.sleep(0.45)

            # Reset positions
            reset_tasks = [self.hw.reset_position(mid) for mid in CYBERGEAR_IDS]
            await asyncio.gather(*reset_tasks)

            await asyncio.sleep(0.45)

            # Set position control mode
            mode_tasks = [self.hw.set_position_control_mode(mid) for mid in CYBERGEAR_IDS]
            await asyncio.gather(*mode_tasks)

            print("CyberGear motors enabled & configured")
            return True
        except Exception as e:
            print(f"Failed to fully enable CyberGear: {e}")
            return False

    async def disable_all(self):
        stop_tasks = [self.hw.stop_motor(mid) for mid in CYBERGEAR_IDS]
        await asyncio.gather(*stop_tasks)
        await asyncio.sleep(0.3)

        disable_tasks = [self.hw.disable_motor(mid) for mid in CYBERGEAR_IDS]
        await asyncio.gather(*disable_tasks)

    async def update(self, joystick, controller):
        now = time.time()
        if now - self.last_command_time < CYBERGEAR_COMMAND_MIN_GAP:
            return

        hat = joystick.get_hat()
        hat_x, hat_y = hat

        btn_y = joystick.get_button(BTN_Y)
        btn_b = joystick.get_button(BTN_EAST)

        command_sent = False

        # Pair control: Y + D-pad vertical → pair 1 (1&3)
        if btn_y and hat_y != 0:
            delta = hat_y * CYBERGEAR_STEP_DEG
            new_pos = self.pair1_pos_deg + delta

            if CYBERGEAR_MIN_DEG <= new_pos <= CYBERGEAR_MAX_DEG:
                self.pair1_pos_deg = new_pos
                print(f"[CyberGear] Pair 1 → {new_pos:.0f}°")

                commands = [
                    (1, deg_to_rad(new_pos)),
                    (3, deg_to_rad(-new_pos))
                ]
                await self._execute_moves(commands)
                command_sent = True

        # Pair control: B + D-pad vertical → pair 2 (2&4)
        elif btn_b and hat_y != 0:
            delta = hat_y * CYBERGEAR_STEP_DEG
            new_pos = self.pair2_pos_deg + delta

            if CYBERGEAR_MIN_DEG <= new_pos <= CYBERGEAR_MAX_DEG:
                self.pair2_pos_deg = new_pos
                print(f"[CyberGear] Pair 2 → {new_pos:.0f}°")

                commands = [
                    (2, deg_to_rad(new_pos)),
                    (4, deg_to_rad(-new_pos))
                ]
                await self._execute_moves(commands)
                command_sent = True

        # Global control (all motors) when no button is held
        elif not btn_y and not btn_b and hat_y != 0:
            delta = hat_y * CYBERGEAR_STEP_DEG
            new_pos = self.current_global_pos_deg + delta

            if CYBERGEAR_MIN_DEG <= new_pos <= CYBERGEAR_MAX_DEG:
                self.current_global_pos_deg = new_pos
                self.pair1_pos_deg = new_pos
                self.pair2_pos_deg = new_pos

                print(f"[CyberGear] All → {new_pos:.0f}°")

                commands = []
                for mid in CYBERGEAR_FORWARD_PAIR:
                    commands.append((mid, deg_to_rad(new_pos)))
                for mid in CYBERGEAR_REVERSE_PAIR:
                    commands.append((mid, deg_to_rad(-new_pos)))

                await self._execute_moves(commands)
                command_sent = True

        if command_sent:
            self.last_command_time = now

    async def _execute_moves(self, motor_commands: list[tuple[int, float]]):
        """Execute multiple position commands with small staggering"""
        tasks = []
        for i, (mid, rad) in enumerate(motor_commands):
            async def delayed_move():
                await asyncio.sleep(i * 0.018)
                await self.hw.move_to_radians(
                    mid, rad,
                    speed=CYBERGEAR_DEFAULT_SPEED,
                    torque=CYBERGEAR_DEFAULT_TORQUE
                )
            tasks.append(delayed_move())

        await asyncio.gather(*tasks)