# control/cybergear.py
from config.constants import *  # ← This line fixes all CYBERGEAR_*, BTN_Y, BTN_EAST
import asyncio
import time
from typing import Optional
from utils.math import deg_to_rad
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from hardware.cybergear import CyberGearMotor
    from hardware.cybergear import CyberGearControlLogic

__all__ = ['CyberGearControlLogic']


class CyberGearControlLogic:
    def __init__(self, hardware: "CyberGearMotor"):
        self.hw = hardware
        self.current_global_pos_deg = 0.0
        self.pair1_pos_deg = 0.0      # motors 1 & 3
        self.pair2_pos_deg = 0.0      # motors 2 & 4
        self.last_command_time = 0.0

    async def enable_all(self) -> bool:
        try:
            await self.hw.connect()

            tasks = [self.hw.enable_motor(mid) for mid in CYBERGEAR_IDS]
            await asyncio.gather(*tasks)
            await asyncio.sleep(0.45)

            reset_tasks = [self.hw.reset_position(mid) for mid in CYBERGEAR_IDS]
            await asyncio.gather(*reset_tasks)
            await asyncio.sleep(0.45)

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

        btn_y = joystick.get_button(BTN_NORTH)   # ← Y button is usually BTN_NORTH (3)
        btn_b = joystick.get_button(BTN_EAST)

        command_sent = False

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

    async def _execute_moves(self, motor_commands):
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