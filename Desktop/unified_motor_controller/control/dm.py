# control/dm.py
from config.constants import *  # ← This fixes BTN_SOUTH, AXIS_*, DM_TARGETS, etc.

import asyncio
import math
from typing import Optional

from hardware.dm_motors import DMMotorGroup
from utils.math import normalize_angle_deg, closest_target


class DMControlLogic:
    def __init__(self, dm_group: DMMotorGroup):
        self.dm = dm_group
        self.moving_to_target = False
        self.target_degrees = [0.0] * 4
        self.first_press = True
        self.button_last = False

    async def enable_all(self) -> bool:
        try:
            self.dm.enable_all()
            return True
        except Exception as e:
            print(f"DM enable failed: {e}")
            return False

    async def disable_all(self):
        try:
            await self.stop_all()
            self.dm.disable_all()
        except Exception as e:
            print(f"DM disable failed: {e}")

    async def stop_all(self):
        if self.dm.controller:
            for motor in self.dm.motors:
                self.dm.controller.control_Vel(motor, 0.0)
                await asyncio.sleep(0.005)

    async def update(self, joystick, controller):
        if not self.dm.controller:
            return

        self.dm.controller.recv()

        current_deg = [
            normalize_angle_deg(math.degrees(m.getPosition()))
            for m in self.dm.motors
        ]

        btn_south = joystick.get_button(BTN_SOUTH)
        if btn_south and not self.button_last:
            if self.first_press:
                self.target_degrees = DM_FIRST_PRESS_TARGETS.copy()
                self.first_press = False
            else:
                for i in range(4):
                    self.target_degrees[i] = closest_target(
                        current_deg[i], DM_TARGETS[i]
                    )
            self.moving_to_target = True

        self.button_last = btn_south

        if self._handle_triggers(joystick):
            return

        if self.moving_to_target:
            await self._position_control_update(current_deg)
        else:
            await self._manual_velocity_control(joystick)

    def _handle_triggers(self, joystick) -> bool:
        lt = joystick.get_axis(AXIS_LEFT_TRIGGER)
        rt = joystick.get_axis(AXIS_RIGHT_TRIGGER)

        speed = 0.0
        if lt > 0.1:
            speed = 1.0
        elif rt > 0.1:
            speed = -1.0

        if abs(speed) > 0.01:
            asyncio.create_task(self._set_all_forward_backward(speed))
            return True
        return False

    async def _set_all_forward_backward(self, speed: float):
        for motor in self.dm.motors:
            self.dm.controller.control_Vel(motor, speed * MAX_DM_SPEED)
            await asyncio.sleep(0.002)

    async def _position_control_update(self, current_deg: list[float]):
        all_arrived = True
        kp = 0.025

        for i, motor in enumerate(self.dm.motors):
            error = normalize_angle_deg(self.target_degrees[i] - current_deg[i])
            if error > 180:
                error -= 360

            vel = max(-MAX_DM_VELOCITY, min(MAX_DM_VELOCITY, kp * error))

            if abs(error) > DM_POSITION_TOLERANCE_DEG:
                all_arrived = False
            else:
                vel = 0.0

            self.dm.controller.control_Vel(motor, vel)

        if all_arrived:
            self.moving_to_target = False
            print("[DM] All motors reached target positions")

        await asyncio.sleep(0.005)

    async def _manual_velocity_control(self, joystick):
        ry_raw = int(joystick.get_axis(AXIS_RIGHT_Y) * 32767)
        lx_raw = int(joystick.get_axis(AXIS_LEFT_X) * 32767)

        fb_speed = 0.0
        if ry_raw < DEADZONE_RY_LOW:
            fb_speed = (ry_raw / -32767.0) * MAX_DM_SPEED
        elif ry_raw > DEADZONE_RY_HIGH:
            fb_speed = -(ry_raw / 32767.0) * MAX_DM_SPEED

        lr_speed = 0.0
        if lx_raw < DEADZONE_LX_LOW:
            lr_speed = -(lx_raw / -32767.0) * MAX_DM_SPEED
        elif lx_raw > DEADZONE_LX_HIGH:
            lr_speed = (lx_raw / 32767.0) * MAX_DM_SPEED

        if abs(fb_speed) > 0.01 or abs(lr_speed) > 0.01:
            for i, motor in enumerate(self.dm.motors):
                vel = fb_speed if i in [0, 1] else -fb_speed
                vel += lr_speed if i in [0, 3] else -lr_speed
                self.dm.controller.control_Vel(motor, vel)
        else:
            await self.stop_all()

        await asyncio.sleep(0.008)