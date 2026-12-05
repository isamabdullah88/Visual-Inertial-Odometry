
import numpy as np
from numpy.typing import NDArray
from imu import Quaternion, Position, euler2quat
from core import EulerAngles

class GroundTruth:
    def __init__(self, hertz: int):
        self.hertz = hertz
        self.dt = 1.0 / hertz

    def generate_gt(self, sequence: str, ttime: int = 100, radius: float = 5.0) -> tuple[list[NDArray[np.float64]], list[Quaternion]]:

        positions = []
        orientations = []
        numsamples = int(ttime * self.hertz)

        if sequence == "stationary":
            self.G2IMU_T = Position(np.array([0, 0, 0], np.float64))
            # Generate a stationary trajectory in 3D space
            positions = [np.array([0, 0, 0]).reshape(-1) for _ in range(ttime)]
            orientations = [euler2quat(EulerAngles(np.array([np.pi/4, np.pi/6, np.pi/3]))) for _ in range(ttime)]
            return positions, orientations

        if sequence == "circle":
            self.G2IMU_T = Position(np.array([radius, 0, 0], np.float64))
            # Generate a circular trajectory in 3D space
            t = np.linspace(0, 4 * np.pi, numsamples)
            x = radius * np.cos(t)
            y = radius * np.sin(t)
            z = np.linspace(0, 1, numsamples)  # Gradually increasing height
            positions = [np.array([x[i], y[i], z[i]]).reshape(-1) for i in range(numsamples)]

            angles = np.linspace(0, -2 * np.pi, numsamples)
            for angle in angles:
                euler = EulerAngles(np.array([angle-np.pi, angle/10, 0]))
                q = euler2quat(euler)
                orientations.append(q)

            return positions, orientations

        if sequence == "line":
            self.G2IMU_T = Position(np.array([0, 0, 0], np.float64))
            
            x = np.linspace(0, radius, numsamples)
            y = np.zeros(numsamples)
            z = np.zeros(numsamples)  # Keep z constant for a flat line
            positions = [np.array([x[i], y[i], z[i]]).reshape(-1) for i in range(numsamples)]

            angles = np.linspace(0, -2 * np.pi, numsamples)
            for i in range(numsamples):
                euler = EulerAngles(np.array([angles[i], 0, 0]))
                q = euler2quat(euler)
                orientations.append(q)

            return positions, orientations