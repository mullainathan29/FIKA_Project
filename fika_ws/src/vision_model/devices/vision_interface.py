import asyncio
from abc import ABC, abstractmethod

class VisionInterface(ABC):
    @abstractmethod
    async def detect_glass(self, minimum_confidence: float, expected_lux: float) -> bool: ...

class MockVision(VisionInterface):
    connected = True
    confidence_pct = 100.0
    delay_s = 0.0

    async def detect_glass(self, minimum_confidence: float, expected_lux: float):
        await asyncio.sleep(self.delay_s)
        if not self.connected:
            raise ConnectionError("Vision connection lost")
        return self.confidence_pct >= minimum_confidence
