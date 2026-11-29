from core import setup_logging
import logging
from core.datatypes import AngularVelocity, LinearAcceleration
import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from imu import IMUState
from imu import Quaternion, Velocity, Position, Bias, CovarianceMatrix

gt_path = "../Datasets/machine_hall/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv"
imu_path = "../Datasets/machine_hall/MH_01_easy/mav0/imu0/data.csv"

setup_logging()
logger = logging.getLogger()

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

# 2. Extract initial state from aligned Ground Truth row
initposition = gtdata.iloc[gt_init_idx, 1:4].to_numpy(dtype=np.float64)

# Fix: EuRoC [qw, qx, qy, qz] -> JPL [qx, qy, qz, qw] (cyclic left-shift, not index 0<->3 swap)
gt_q_ham = gtdata.iloc[gt_init_idx, 4:8].to_numpy(dtype=np.float64)
initquaternion = np.array([gt_q_ham[1], gt_q_ham[2], gt_q_ham[3], gt_q_ham[0]], dtype=np.float64)

initvelocity = gtdata.iloc[gt_init_idx, 8:11].to_numpy(dtype=np.float64)
initbiasomega = gtdata.iloc[gt_init_idx, 11:14].to_numpy(dtype=np.float64)
initbiasacc = gtdata.iloc[gt_init_idx, 14:17].to_numpy(dtype=np.float64)

quaternion = Quaternion(initquaternion)
quaternion.normalize()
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
def get_cov_matrix(cov_obj: CovarianceMatrix) -> np.ndarray:
    for attr in ("array", "matrix", "P", "cov", "data"):
        if hasattr(cov_obj, attr):
            return getattr(cov_obj, attr)
    raise AttributeError("Could not find underlying NumPy array attribute on CovarianceMatrix.")


# 3. Propagate IMU state & covariance and log trajectory
N_STEPS = 400  # 2.0 seconds at 200 Hz
times_sec = []
est_positions = []
gt_positions = []
pos_covs = []

for i in range(imu_start_idx, imu_start_idx + N_STEPS):
    dt = (float(t_imu[i + 1]) - float(t_imu[i])) * 1e-9
    omega = AngularVelocity(imudata.iloc[i, 1:4].to_numpy(dtype=np.float64))
    acc = LinearAcceleration(imudata.iloc[i, 4:7].to_numpy(dtype=np.float64))

    imuState.propagateIMUCovariance(dt, omega, acc)
    imuState.propagateIMU(dt, omega, acc)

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

# exit()

# --- Helper: 3D Covariance Ellipsoid Surface ---
def create_ellipsoid_surface(center: np.ndarray, cov_3x3: np.ndarray, n_sigma: float = 3.0, n_pts: int = 20):
    eigvals, eigvecs = np.linalg.eigh(cov_3x3)
    radii = n_sigma * np.sqrt(np.maximum(eigvals, 1e-12))

    u = np.linspace(0, 2 * np.pi, n_pts)
    v = np.linspace(0, np.pi, n_pts)
    x = np.outer(np.cos(u), np.sin(v))
    y = np.outer(np.sin(u), np.sin(v))
    z = np.outer(np.ones_like(u), np.cos(v))

    pts = np.stack([x * radii[0], y * radii[1], z * radii[2]], axis=-1) @ eigvecs.T + center
    return pts[:, :, 0], pts[:, :, 1], pts[:, :, 2]


# --- Figure 1: Full-Screen 3D Trajectory + 3σ Covariance Ellipsoids ---
fig_3d = go.Figure()

fig_3d.add_trace(go.Scatter3d(
    x=gt_positions[:, 0], y=gt_positions[:, 1], z=gt_positions[:, 2],
    mode="lines", name="Ground Truth",
    line=dict(color="black", width=6),
))

fig_3d.add_trace(go.Scatter3d(
    x=est_positions[:, 0], y=est_positions[:, 1], z=est_positions[:, 2],
    mode="lines", name="IMU Propagated Position",
    line=dict(color="royalblue", width=6),
))

ellipsoid_indices = np.linspace(0, len(est_positions) - 1, 8, dtype=int)
for idx in ellipsoid_indices:
    ex, ey, ez = create_ellipsoid_surface(est_positions[idx], pos_covs[idx], n_sigma=3.0)
    is_first = bool(idx == ellipsoid_indices[0])
    fig_3d.add_trace(go.Surface(
        x=ex, y=ey, z=ez,
        opacity=0.22,
        colorscale=[[0, "crimson"], [1, "crimson"]],
        showscale=False,
        name="3σ Uncertainty Ellipsoid" if is_first else None,
        showlegend=is_first,
    ))

fig_3d.update_layout(
    title=dict(text="3D IMU Propagation vs. Ground Truth (with 3σ Covariance Ellipsoids)", x=0.02, y=0.96),
    autosize=False,
    width=1000,
    height=650,
    margin=dict(l=20, r=20, t=50, b=20),
    legend=dict(x=0.02, y=0.90, bgcolor="rgba(255,255,255,0.8)"),
    scene=dict(
        xaxis_title="X (m)",
        yaxis_title="Y (m)",
        zaxis_title="Z (m)",
        aspectmode="cube",
        camera=dict(eye=dict(x=1.4, y=1.4, z=1.0)),
    ),
)

fig_3d.show(config={"responsive": True})


# --- Figure 2: Full-Width Position X, Y, Z & ±3σ Uncertainty Cone Over Time ---
sigma_xyz = np.sqrt(np.diagonal(pos_covs, axis1=1, axis2=2))
axis_labels = ["X (m)", "Y (m)", "Z (m)"]

fig_ts = make_subplots(rows=3, cols=1, shared_xaxes=True, subplot_titles=axis_labels, vertical_spacing=0.06)

for ax_i in range(3):
    row = ax_i + 1
    upper = est_positions[:, ax_i] + 3.0 * sigma_xyz[:, ax_i]
    lower = est_positions[:, ax_i] - 3.0 * sigma_xyz[:, ax_i]

    fig_ts.add_trace(go.Scatter(
        x=np.concatenate([times_sec, times_sec[::-1]]),
        y=np.concatenate([upper, lower[::-1]]),
        fill="toself",
        fillcolor="rgba(65, 105, 225, 0.2)",
        line=dict(color="rgba(255,255,255,0)"),
        name="±3σ Covariance Bound",
        showlegend=(ax_i == 0),
    ), row=row, col=1)

    fig_ts.add_trace(go.Scatter(
        x=times_sec, y=est_positions[:, ax_i],
        mode="lines", name="IMU Estimate",
        line=dict(color="royalblue", width=2.5),
        showlegend=(ax_i == 0),
    ), row=row, col=1)

    fig_ts.add_trace(go.Scatter(
        x=times_sec, y=gt_positions[:, ax_i],
        mode="lines", name="Ground Truth",
        line=dict(color="black", width=2.5, dash="dash"),
        showlegend=(ax_i == 0),
    ), row=row, col=1)

fig_ts.update_xaxes(title_text="Time (s)", row=3, col=1)
fig_ts.update_layout(
    title=dict(text="IMU Position & Growing ±3σ Uncertainty vs. Ground Truth", x=0.02),
    autosize=True,
    width=1000,
    height=700,
    margin=dict(l=60, r=30, t=100, b=50),
    legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1.0),
)
fig_ts.show(config={"responsive": True})