import numpy as np
from core.datatypes import EulerAngles
from imu.quaternion import Quaternion



def euler2quat(euler: EulerAngles) -> Quaternion:
    cy = np.cos(euler.yaw/2)
    sy = np.sin(euler.yaw/2)
    cp = np.cos(euler.pitch/2)
    sp = np.sin(euler.pitch/2)
    cr = np.cos(euler.roll/2)
    sr = np.sin(euler.roll/2)

    w = cr*cp*cy + sr*sp*sy
    x = sr*cp*cy - cr*sp*sy
    y = cr*sp*cy + sr*cp*sy
    z = cr*cp*sy - sr*sp*cy

    quat = Quaternion(np.array([x, y, z, w]))
    quat.normalize()
    return quat


def quat2euler(quat: Quaternion) -> EulerAngles:
    roll = np.atan2(2*(quat.w*quat.x + quat.y*quat.z), 1 - 2*(quat.x**2 + quat.y**2))
    pitch = np.arcsin(np.clip(2*(quat.w*quat.y - quat.x*quat.z), -1, 1))
    yaw = np.atan2(2*(quat.w*quat.z + quat.x*quat.y), 1 - 2*(quat.y**2 + quat.z**2))

    return EulerAngles(np.array([yaw, pitch, roll]))