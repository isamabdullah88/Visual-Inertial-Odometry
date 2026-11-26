import numpy as np
from imu.quaternion import Quaternion
from imu.bias import Bias
from core.datatypes import EulerAngles, AngularVelocity
from imu.utilities import euler2quat, quat2euler

def test_euler2quaternion():
    for _ in range(100):
        yaw = np.random.uniform(-np.pi, np.pi, size=1)[0]
        pitch = np.random.uniform(-np.pi/2, np.pi/2, size=1)[0]
        roll = np.random.uniform(-np.pi, np.pi, size=1)[0]
        eulerangles = EulerAngles(np.array([yaw, pitch, roll]))
        quat = euler2quat(eulerangles)
        eulerangles_recovered = quat2euler(quat)
        assert np.allclose(eulerangles.array, eulerangles_recovered.array, atol=1e-6), f"Failed for yaw={yaw}, pitch={pitch}, roll={roll}"

def test_yawframe():
    yaw = np.pi / 2
    xaxis = np.array([1, 0, 0])
    quat_yaw90 = euler2quat(EulerAngles(np.array([yaw, 0, 0])))
    axis_I = quat_yaw90.rotationmat() @ xaxis
    assert np.allclose(axis_I, np.array([0, -1, 0]), atol=1e-6)

def test_multiplication_order():
    quat1 = euler2quat(EulerAngles(np.array([0.4, -0.2, 0.1])))
    quat2 = euler2quat(EulerAngles(np.array([-0.3, 0.5, -0.6])))
    assert np.allclose((quat1 * quat2).rotationmat(), quat1.rotationmat() @ quat2.rotationmat()), "Doesn't preserve right-to-left multiplication order"

def test_inverse_identity():
    quat = euler2quat(EulerAngles(np.array([0.4, -0.2, 0.1])))
    quat_inv = Quaternion(np.array([-quat.x, -quat.y, -quat.z, quat.w]))
    assert np.allclose((quat * quat_inv).rotationmat(), np.eye(3)), "Quaternion inverse does not yield identity"
    assert np.allclose(quat_inv.rotationmat(), quat.rotationmat().T), "Quaternion inverse does not yield transpose"

def test_propagation():
    angvel = AngularVelocity(np.array([0.0, 0.0, np.pi/2]))
    quat = Quaternion(np.array([0.0, 0.0, 0.0, 1.0]))
    bias = Bias(np.array([0.0, 0.0, 0.0]))
    dt = 0.005
    for _ in range(200):
        quat.propagate(dt, angvel, bias)

    print("Final quaternion after propagation:", quat.array)
    print("Final Euler angles after propagation:", quat2euler(quat).array)
    assert np.allclose(quat.array, euler2quat(EulerAngles(np.array([np.pi/2, 0.0, 0.0]))).array, atol=1e-12), "Quaternion propagation does not yield expected result"