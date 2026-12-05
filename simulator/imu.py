import numpy as np
from numpy.typing import NDArray
from imu import Quaternion
import logging

class IMUModel:
    def __init__(self, hertz: int, noiseomega: float = 0.01, noiseacc: float = 0.1, biasomega: NDArray[np.float64] = np.zeros(3), 
                 biasacc: NDArray[np.float64] = np.zeros(3)):
        
        self.hertz = hertz
        self.dt = 1.0 / hertz
        self.noiseomega = noiseomega
        self.biasomega = biasomega  # Gyroscope bias

        self.noiseacc = noiseacc
        self.g = np.array([0, 0, -9.81])  # Gravity vector in m/s^2
        self.biasacc = biasacc  # Accelerometer bias

        self._logger = logging.getLogger(name=__class__.__name__)


    def quat2omega(self, deltaq: Quaternion, dt: float) -> NDArray[np.float64]:
        x, y, z, w = deltaq.x, deltaq.y, deltaq.z, deltaq.w

        if w < 0.0:
            x, y, z, w = -x, -y, -z, -w

        normv = np.linalg.norm([x, y, z])
        if normv < 1e-8:
            omega = (2.0 / dt) * np.array([x, y, z])
        else:
            theta = 2.0 * np.arctan2(normv, w)
            omega = (theta / (normv * dt)) * np.array([x, y, z])
        return omega


    def omega(self, quatprev: Quaternion, quatcurr: Quaternion, dt: float) -> NDArray[np.float64]:
        deltaq = quatcurr * quatprev.inverse()
        omega = self.quat2omega(deltaq, dt)
        return omega


    def acceleration(self, posprev: NDArray[np.float64], poscurr: NDArray[np.float64], posnext: NDArray[np.float64],
                     quaternion: Quaternion, dt: float) -> NDArray[np.float64]:
        aG = (posnext - 2 * poscurr + posprev) * (1 / (dt ** 2))
        a = quaternion.rotationmat() @ (aG - self.g) + self.biasacc + self.noiseacc * np.random.randn(3)
        return a

        
    def generate_imu(self, positions: list[NDArray[np.float64]], orientations: list[Quaternion]) -> tuple[list[NDArray[np.float64]], list[NDArray[np.float64]]]:
        numsamples = len(positions)
        
        accs = []
        omegas = []

        for i in range(1, numsamples-1):
            # Compute angular velocity (in body frame)
            qprev = orientations[i - 1]
            qcurr = orientations[i]

            posprev = positions[i - 1]
            poscurr = positions[i]
            posnext = positions[i + 1]

            # Compute angular velocity (in body frame)
            omega = self.omega(qprev, qcurr, self.dt)

            # Compute linear acceleration (in body frame)
            acc = self.acceleration(posprev, poscurr, posnext, qcurr, self.dt)

            accs.append(acc)
            omegas.append(omega)

        return accs, omegas