"""All lengths in metres, angles in radians, time in seconds."""
from dataclasses import dataclass
import math
@dataclass(frozen=True)
class Config:
    pitch: float = .18
    wall: float = .006
    width: float = .10
    length: float = .11
    track: float = .09
    wheel_diameter: float = .032
    rpm: float = 250
    dt: float = .01
    motor_tau: float = .055
    search_speed: float = .18
    speed_speed: float = .30
    range_max: float = 1.2
    @property
    def max_speed(self): return math.pi*self.wheel_diameter*self.rpm/60
