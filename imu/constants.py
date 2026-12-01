from typing import ClassVar
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class NoiseOmega:
    NOISE: ClassVar[float] = (1.6968e-04)**2
    BIAS: ClassVar[float] = (1.9393e-05)**2


@dataclass(frozen=True, slots=True)
class NoiseAcc:
    NOISE: ClassVar[float] = (2.0000e-3)**2
    BIAS: ClassVar[float] = (3.0000e-3)**2


IMU_STATE_DIMS: int = 15 # IMU state dimensions treating quaternion as 3 DoF (error state representation)