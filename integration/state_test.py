from core import setup_logging
import logging
from core.datatypes import AngularVelocity, LinearAcceleration
import numpy as np
import cv2

from imu import IMUState
from imu import Quaternion, Velocity, Position, Bias, CovarianceMatrix
from state import State

from datasets import EuRoCDataset

setup_logging(level=logging.DEBUG)

logger = logging.getLogger()


dataset = EuRoCDataset("../Datasets/machine_hall/MH_01_easy")
dataset.align_imu_cam_gt()
# dataset.offset_readings(3000)

gtdata = dataset.gtreadings()

timestamp_init = gtdata["timestamp"]
quaternion = Quaternion(gtdata["quaternion"])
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

N_STEPS = 800
times_sec = []
est_positions = []
gt_positions = []
pos_covs = []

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
        # cv2.imshow("Camera Image", img)
        # cv2.waitKey(0)
        # logger.info(f"Camera image available at timestamp: {timestamp} with shape: {img.shape}")
        state.augment(img)

        if len(readings) == 2:
            logger.info(f"Second reading available at timestamp: {readings[1]['timestamp']}")
            dt2 = (readings[1]["timestamp"] - timestamp) * 1e-9
            omega2 = AngularVelocity(readings[1]["imu_omega"])
            acc2 = LinearAcceleration(readings[1]["imu_acceleration"])
            state.propagate(dt2, omega2, acc2)

    # Update the state with the camera measurements if there are tracked features
    state.update()

    logger.info("\n")
    logger.info(f"--------Step {i + 1}/{N_STEPS}: dt={dt:.6f}s, t={timestamp * 1e-9:.6f}s--------")
    logger.info("\n")

    times_sec.append(timestamp * 1e-9)
    estpos = state.imu_state.position.array.copy()
    est_positions.append(estpos)
    logger.info(f"Estimated Position -> x: {estpos[0]:.6f}, y: {estpos[1]:.6f}, z: {estpos[2]:.6f}")

    gtdata = dataset.gtreadings()
    gt_positions.append(gtdata["position"].copy())
    # Mourikis ordering: [q(0:3), bg(3:6), v(6:9), ba(9:12), p(12:15)]
    # poscov = state.P[18:21, 18:21].copy()
    poscov = state.P[12:15, 12:15].copy()
    logger.info(f"Position Covariance -> {poscov.shape}")
    logger.info(f"Cov shape: {state.P.shape}")
    # exit()
    
    pos_covs.append(poscov)
    timestamp_init = timestamp

times_sec = np.array(times_sec)
est_positions = np.array(est_positions)
gt_positions = np.array(gt_positions)
pos_covs = np.array(pos_covs)

from .imu_test import imu_test
imu_positions = imu_test(N_STEPS)
from .state_visualize import plot_trajectory
plot_trajectory(times_sec-times_sec[0], gt_positions, imu_positions, est_positions, pos_covs)
# from .imu_visualize import plot_trajectory
# plot_trajectory(times_sec, gt_positions, est_positions, pos_covs)