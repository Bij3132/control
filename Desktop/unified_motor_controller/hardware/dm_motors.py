# hardware/dm_motors.py
import serial
import time
from typing import List

from .DM_CAN_Library import Motor, MotorControl, DM_Motor_Type
from hardware.ports import find_dm_port
from config.constants import DM_SLAVE_IDS, DM_MASTER_BASE, DM_BAUDRATE


class DMMotorGroup:
    def __init__(self):
        self.serial: serial.Serial = None
        self.controller: MotorControl = None
        self.motors: List[Motor] = []

    def connect(self):
        port = find_dm_port()
        self.serial = serial.Serial(port, DM_BAUDRATE, timeout=0.5)
        self.controller = MotorControl(self.serial)

        for i, slave_id in enumerate(DM_SLAVE_IDS):
            motor = Motor(
                DM_Motor_Type.DM6006,
                SlaveID=slave_id,
                MasterID=DM_MASTER_BASE + i
            )
            self.controller.addMotor(motor)
            self.motors.append(motor)

        print(f"Connected to {len(self.motors)} DM motors")

    def enable_all(self):
        for motor in self.motors:
            self.controller.enable(motor)
            time.sleep(0.08)

    def disable_all(self):
        for motor in self.motors:
            self.controller.disable(motor)
            time.sleep(0.08)

    def recv(self):
        if self.controller:
            self.controller.recv()

    def close(self):
        if self.serial and self.serial.is_open:
            self.serial.close()