# input/joystick.py
import pygame
from config.constants import *

class JoystickHandler:
    def __init__(self):
        self.js = None

    async def initialize(self) -> bool:
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            print("No joystick detected!")
            return False

        self.js = pygame.joystick.Joystick(0)
        self.js.init()
        print(f"Joystick initialized: {self.js.get_name()}")
        return True

    async def update(self):
        pygame.event.pump()

    def get_axis(self, axis_id: int) -> float:
        return self.js.get_axis(axis_id) if self.js else 0.0

    def get_button(self, btn_id: int) -> bool:
        return self.js.get_button(btn_id) if self.js else False

    def get_hat(self, hat_id: int = 0) -> tuple:
        if self.js and self.js.get_numhats() > 0:
            return self.js.get_hat(hat_id)
        return (0, 0)