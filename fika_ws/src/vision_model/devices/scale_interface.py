import asyncio
from abc import ABC, abstractmethod

class ScaleInterface(ABC):
    @abstractmethod
    async def tare(self): ...

    @abstractmethod
    async def read_mass(self) -> float: ...

class MockScale(ScaleInterface):
    def __init__(self):
        self.connected = True
        self.mass_g = 0.0

    async def tare(self):
        await self.read_mass()
        self.mass_g = 0.0

    async def read_mass(self):
        if not self.connected:
            raise ConnectionError("Scale connection lost")
        return self.mass_g

    async def dose(self, target: float, flow: float, tolerance: float, speed: float, robot_speed: float):
        await self.tare()
        loop = asyncio.get_running_loop()
        start = loop.time()
        while await self.read_mass() < target - tolerance:
            await asyncio.sleep(min(0.05, target / flow / robot_speed / speed))
            # Use elapsed monotonic time, not requested sleep length (Windows timer resolution).
            self.mass_g = min(target, (loop.time() - start) * speed * flow * robot_speed)
        return await self.read_mass()
