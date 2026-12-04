from core import setup_logging
import logging
from core.datatypes import AngularVelocity, LinearAcceleration
import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from imu import IMUState
from imu import Quaternion, Velocity, Position, Bias, CovarianceMatrix

def imu_test(N_STEPS: int):
    gt_path = "../Datasets/machine_hall/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv"
    imu_path = "../Datasets/machine_hall/MH_01_easy/mav0/imu0/data.csv"

    gtdata = pd.read_csv(gt_path)
    imudata = pd.read_csv(imu_path)

    print("Ground Truth Samples:", len(gtdata))
    print("IMU Samples:", len(imudata))

    # 1. Align IMU and Ground Truth start timestamps (ns)
    t_imu = imudata.iloc[:, 0].to_numpy(dtype=np.int64)
    t_gt = gtdata.iloc[:, 0].to_numpy(dtype=np.int64)

    start_time = max(t_imu[0], t_gt[0])
    imu_start_idx = int(np.searchsorted(t_imu, start_time))
    gt_init_idx = int(np.argmin(np.abs(t_gt - t_imu[imu_start_idx])))
    # logger.info(f"IMU start index  {imu_start_idx}, timestamp: {t_imu[imu_start_idx]}")
    # logger.info(f"Ground Truth start index  {gt_init_idx}, timestamp: {t_gt[gt_init_idx]}")

    # 2. Extract initial state from aligned Ground Truth row
    initposition = gtdata.iloc[gt_init_idx, 1:4].to_numpy(dtype=np.float64)

    # Fix: EuRoC [qw, qx, qy, qz] -> JPL [qx, qy, qz, qw] (cyclic left-shift, not index 0<->3 swap)
    gt_q_ham = gtdata.iloc[gt_init_idx, 4:8].to_numpy(dtype=np.float64)
    initquaternion = np.array([gt_q_ham[1], gt_q_ham[2], gt_q_ham[3], gt_q_ham[0]], dtype=np.float64)

    initvelocity = gtdata.iloc[gt_init_idx, 8:11].to_numpy(dtype=np.float64)
    initbiasomega = gtdata.iloc[gt_init_idx, 11:14].to_numpy(dtype=np.float64)
    initbiasacc = gtdata.iloc[gt_init_idx, 14:17].to_numpy(dtype=np.float64)

    quaternion = Quaternion(initquaternion)
    velocity = Velocity(initvelocity)
    position = Position(initposition)
    omegabias = Bias(initbiasomega)
    accbias = Bias(initbiasacc)
    covariance = CovarianceMatrix(np.eye(15) * 1e-4)

    imuState = IMUState(
        quaternion,
        velocity,
        position,
        omegabias,
        accbias,
        covariance,
    )

    # acc0 = imudata.iloc[imu_start_idx, 4:7].to_numpy(dtype=np.float64)
    # a_body = acc0 - imuState.accbias.array
    # g_G = np.array([0.0, 0.0, -9.81])

    # print("Using C.T @ a_body + g_G:", imuState.quaternion.rotationmat().T @ a_body + g_G)  # Should be ~ [0, 0, 0]
    # print("Using C   @ a_body + g_G:", imuState.quaternion.rotationmat()   @ a_body + g_G)  # Will show ~5-7 m/s^2 error!
    # exit()

    # Helper to read underlying 15x15 numpy array from CovarianceMatrix regardless of field name
    # def get_cov_matrix(cov_obj: CovarianceMatrix) -> np.ndarray:
    #     for attr in ("array", "matrix", "P", "cov", "data"):
    #         if hasattr(cov_obj, attr):
    #             return getattr(cov_obj, attr)
    #     raise AttributeError("Could not find underlying NumPy array attribute on CovarianceMatrix.")


    # 3. Propagate IMU state & covariance and log trajectory
    # N_STEPS = 400  # 2.0 seconds at 200 Hz
    times_sec = []
    est_positions = []
    gt_positions = []
    pos_covs = []

    for i in range(imu_start_idx, imu_start_idx + N_STEPS):
        dt = (float(t_imu[i + 1]) - float(t_imu[i])) * 1e-9
        omega = AngularVelocity(imudata.iloc[i, 1:4].to_numpy(dtype=np.float64))
        acc = LinearAcceleration(imudata.iloc[i, 4:7].to_numpy(dtype=np.float64))

        imuState.propagateIMU(dt, omega, acc)
        imuState.propagateIMUCovariance(dt, omega, acc)

        # Ground truth corresponding to t_imu[i + 1]
        gt_idx = int(np.argmin(np.abs(t_gt - t_imu[i + 1])))
        # P_full = imuState.covariance.matrix.copy()

        times_sec.append((t_imu[i + 1] - t_imu[imu_start_idx]) * 1e-9)
        est_positions.append(imuState.position.array.copy())
        gt_positions.append(gtdata.iloc[gt_idx, 1:4].to_numpy(dtype=np.float64))
        # Mourikis ordering: [q(0:3), bg(3:6), v(6:9), ba(9:12), p(12:15)]
        poscov = imuState.covariance.positioncov().copy()
        velcov = imuState.covariance.velocitycov().copy()
        oricov = imuState.covariance.orientationcov().copy()
        # print(f"Step {i - imu_start_idx + 1}/{N_STEPS}: dt={dt:.6f}s, t={times_sec[-1]:.6f}s")
        # print(f"Position Covariance: x:{poscov[0,0]:.6f}, y:{poscov[1,1]:.6f}, z:{poscov[2,2]:.6f}")
        # print(f"Velocity Covariance: x:{velcov[0,0]:.6f}, y:{velcov[1,1]:.6f}, z:{velcov[2,2]:.6f}")
        # print(f"Orientation Covariance: x:{oricov[0,0]:.6f}, y:{oricov[1,1]:.6f}, z:{oricov[2,2]:.6f}")
        pos_covs.append(poscov)

    times_sec = np.array(times_sec)
    est_positions = np.array(est_positions)
    gt_positions = np.array(gt_positions)
    pos_covs = np.array(pos_covs)

    # from .imu_visualize import plot_trajectory
    # plot_trajectory(times_sec, gt_positions, est_positions, pos_covs)
    return est_positions



if __name__ == "__main__":
    setup_logging()
    logger = logging.getLogger(__name__)
    N_STEPS = 400
    imu_test(N_STEPS)