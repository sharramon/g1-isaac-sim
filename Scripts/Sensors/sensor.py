"""Common lifecycle contract. Concrete sensors need not inherit from Sensor."""

from dataclasses import dataclass
from typing import Protocol

from .sensor_config import OutputSettings


@dataclass(frozen=True)
class SensorOutput:
    settings: OutputSettings
    path: str
    parent_scale: float
    units: float


class Sensor(Protocol):
    outputs: dict[str, SensorOutput]

    @property
    def products(self) -> dict: ...

    def validate(self, stage, robot) -> None: ...
    def start(self, stage, robot, *, attach_readers: bool = True) -> None: ...
    def read(self) -> dict: ...
    def close(self) -> None: ...
