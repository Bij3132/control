import asyncio
class SensorManager:
    def __init__(self):
        self.running = False

    async def start(self):
        self.running = True

    async def shutdown(self):
        self.running = False
        await asyncio.sleep(0)
