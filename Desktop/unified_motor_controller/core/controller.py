"""Unified motor controller coordinating all motor hardware"""

from typing import Optional
from config.constants import *  # MAIN_LOOP_DT, BTN_Y, BTN_LB, BTN_RB, etc.

import asyncio
import time

from hardware.dm_motors import DMMotorGroup
from input.joystick import JoystickHandler
from control.dm import DMControlLogic
from control.cybergear import CyberGearControlLogic
from hardware.cybergear import CyberGearMotor


class UnifiedController:
    """Central controller managing DM motors, CyberGear motors, joystick, and sensors"""
    
    def __init__(self):
        self.dm_group: Optional[DMMotorGroup] = None
        self.cybergear: Optional[CyberGearMotor] = None
        self.joystick: Optional[JoystickHandler] = None
        self.dm_logic: Optional[DMControlLogic] = None
        self.cybergear_logic: Optional[CyberGearControlLogic] = None

        self.motors_enabled = False
        self.last_enable_disable_time = 0.0

    async def initialize(self):
        print("\n" + "="*60)
        print("INITIALIZING UNIFIED MOTOR CONTROLLER")
        print("="*60)

        # Initialize joystick
        self.joystick = JoystickHandler()
        if not await self.joystick.initialize():
            print("⚠ Joystick failed - continuing without")

        # Initialize DM motors
        try:
            self.dm_group = DMMotorGroup()
            self.dm_group.connect()
            self.dm_logic = DMControlLogic(self.dm_group)
            print("✓ DM motors initialized")
        except Exception as e:
            print(f"✗ DM init failed: {e}")

        # Initialize CyberGear motors
        try:
            self.cybergear = CyberGearMotor()
            await self.cybergear.connect()
            self.cybergear_logic = CyberGearControlLogic(self.cybergear)
            print("✓ CyberGear motors initialized")
        except Exception as e:
            print(f"✗ CyberGear init failed: {e}")

        print("="*60 + "\n")

    async def enable_all_motors(self):
        """Enable all motor systems"""
        if self.motors_enabled:
            return

        print("\nEnabling all motors...")
        success = True

        if self.dm_logic:
            success &= await self.dm_logic.enable_all()

        if self.cybergear_logic:
            success &= await self.cybergear_logic.enable_all()

        self.motors_enabled = success
        print("Motors enabled!" if success else "Failed to enable all motors")

    async def disable_all_motors(self):
        """Disable all motor systems"""
        if not self.motors_enabled:
            return

        print("\nDisabling all motors...")
        if self.dm_logic:
            await self.dm_logic.disable_all()
        if self.cybergear_logic:
            await self.cybergear_logic.disable_all()

        self.motors_enabled = False
        print("Motors disabled")

    async def run(self):
        """Main control loop"""
        print("\nMain loop started. Press Ctrl+C to exit.")
        dt = MAIN_LOOP_DT
        next_cycle = time.perf_counter() + dt

        try:
            while True:
                # Update joystick
                if self.joystick:
                    await self.joystick.update()

                # Check for enable/disable commands (Y + LB/RB)
                now = time.perf_counter()
                if now - self.last_enable_disable_time > 0.35:
                    if self.joystick:
                        btn_y = self.joystick.get_button(BTN_Y)
                        if btn_y:
                            btn_lb = self.joystick.get_button(BTN_LB)
                            btn_rb = self.joystick.get_button(BTN_RB)
                            
                            if btn_lb:
                                await self.enable_all_motors()
                                self.last_enable_disable_time = now
                            elif btn_rb:
                                await self.disable_all_motors()
                                self.last_enable_disable_time = now

                # Update motor control logic if enabled
                if self.motors_enabled and self.joystick:
                    if self.dm_logic:
                        await self.dm_logic.update(self.joystick, self)
                    if self.cybergear_logic:
                        await self.cybergear_logic.update(self.joystick, self)

                # Sleep to maintain loop timing
                sleep_time = next_cycle - time.perf_counter()
                if sleep_time > 0:
                    await asyncio.sleep(sleep_time)
                next_cycle += dt

        except KeyboardInterrupt:
            print("\nShutdown by user...")

    async def shutdown(self):
        """Clean shutdown of all systems"""
        print("\n" + "="*60)
        print("SHUTDOWN")
        print("="*60)

        await self.disable_all_motors()

        if self.dm_group:
            self.dm_group.close()

        if self.cybergear:
            await self.cybergear.disconnect()

        print("Shutdown complete")
        print("="*60 + "\n")