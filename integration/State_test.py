from core import setup_logging
import logging
from core.datatypes import AngularVelocity, LinearAcceleration
import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from imu import IMUState
from imu import Quaternion, Velocity, Position, Bias, CovarianceMatrix
from state import State

from .euroc import EuRoCDataset
from .visualize import plot_trajectory

setup_logging(level=logging.DEBUG)
logger = logging.getLogger()


dataset = EuRoCDataset("../Datasets/machine_hall/MH_01_easy")
dataset.align_imu_cam_gt()

gtdata = dataset.gtreadings()

timestamp_init = gtdata["timestamp"]
quaternion = Quaternion(gtdata["quaternion"])
quaternion.normalize()
velocity = Velocity(gtdata["velocity"])
position = Position(gtdata["position"])
omegabias = Bias(gtdata["bias_omega"])
accbias = Bias(gtdata["bias_acceleration"])
covariance = CovarianceMatrix(np.eye(15) * 1e-4)

IMUstate = IMUState(
    quaternion,
    velocity,
    position,
    omegabias,
    accbias,
    covariance,
)


state = State(IMUstate)

# 3. Propagate IMU state & covariance and log trajectory
N_STEPS = 100  # 2.0 seconds at 200 Hz
times_sec = []
est_positions = []
gt_positions = []
pos_covs = []

# timestamp_p = dataset.synchronized_readings()[0]["timestamp"]
# timestamp_init = timestamp_p

for i in range(N_STEPS):
    readings = dataset.synchronized_readings()

    if len(readings) == 2:
        logger.info(f"readings count: {len(readings)}")

    timestamp = readings[0]["timestamp"]
    imu_omega = readings[0]["imu_omega"]
    imu_acceleration = readings[0]["imu_acceleration"]

    dt = (timestamp - timestamp_init) * 1e-9
    omega = AngularVelocity(imu_omega)
    acc = LinearAcceleration(imu_acceleration)

    state.propagate(dt, omega, acc)

    if readings[0]["cam_img"] is not None:
        img = readings[0]["cam_img"]
        logger.info(f"Camera image available at timestamp: {timestamp} with shape: {img.shape}")
        state.augment(img)

        if len(readings) == 2:
            logger.info(f"Second reading available at timestamp: {readings[1]['timestamp']}")
            dt2 = (readings[1]["timestamp"] - timestamp) * 1e-9
            omega2 = AngularVelocity(readings[1]["imu_omega"])
            acc2 = LinearAcceleration(readings[1]["imu_acceleration"])
            state.propagate(dt2, omega2, acc2)

    # Update the state with the camera measurements if there are tracked features
    state.update()
    # Ground truth corresponding to t_imu[i + 1]

    times_sec.append(timestamp * 1e-9)
    est_positions.append(state.imu_state.position.array.copy())

    gtdata = dataset.gtreadings()
    gt_positions.append(gtdata["position"].copy())
    # Mourikis ordering: [q(0:3), bg(3:6), v(6:9), ba(9:12), p(12:15)]
    poscov = state.P_IMU[12:15, 12:15].copy()
    # velcov = imuState.covariance.velocitycov().copy()
    # oricov = imuState.covariance.orientationcov().copy()
    # print(f"Step {i - imu_start_idx + 1}/{N_STEPS}: dt={dt:.6f}s, t={times_sec[-1]:.6f}s")
    # print(f"Position Covariance: x:{poscov[0,0]:.6f}, y:{poscov[1,1]:.6f}, z:{poscov[2,2]:.6f}")
    # print(f"Velocity Covariance: x:{velcov[0,0]:.6f}, y:{velcov[1,1]:.6f}, z:{velcov[2,2]:.6f}")
    # print(f"Orientation Covariance: x:{oricov[0,0]:.6f}, y:{oricov[1,1]:.6f}, z:{oricov[2,2]:.6f}")
    pos_covs.append(poscov)
    timestamp_init = timestamp

times_sec = np.array(times_sec)
est_positions = np.array(est_positions)
gt_positions = np.array(gt_positions)
pos_covs = np.array(pos_covs)

plot_trajectory(times_sec, est_positions, gt_positions, pos_covs)