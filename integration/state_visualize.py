import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots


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


def plot_trajectory(
    times_sec: np.ndarray = None,
    gt_positions: np.ndarray = None,
    imu_positions: np.ndarray = None,
    est_positions: np.ndarray = None,
    pos_covs: np.ndarray = None,
):
    if any(arr is None for arr in (times_sec, gt_positions, imu_positions, est_positions, pos_covs)):
        raise ValueError("All input arrays (times_sec, gt_positions, imu_positions, est_positions, pos_covs) must be provided.")

    if not (len(times_sec) == len(gt_positions) == len(imu_positions) == len(est_positions) == len(pos_covs)):
        raise ValueError("All input arrays must have the same length.")

    # --- Figure 1: Full-Screen 3D Trajectory + Filter 3σ Covariance Ellipsoids ---
    fig_3d = go.Figure()

    fig_3d.add_trace(go.Scatter3d(
        x=gt_positions[:, 0], y=gt_positions[:, 1], z=gt_positions[:, 2],
        mode="lines", name="Ground Truth",
        line=dict(color="black", width=6),
    ))

    fig_3d.add_trace(go.Scatter3d(
        x=imu_positions[:, 0], y=imu_positions[:, 1], z=imu_positions[:, 2],
        mode="lines", name="IMU Propagated (Open-Loop)",
        line=dict(color="darkorange", width=4, dash="dash"),
    ))

    fig_3d.add_trace(go.Scatter3d(
        x=est_positions[:, 0], y=est_positions[:, 1], z=est_positions[:, 2],
        mode="lines", name="MSCKF Filter Estimate",
        line=dict(color="royalblue", width=6),
    ))

    # ellipsoid_indices = np.linspace(0, len(est_positions) - 1, 8, dtype=int)
    # for idx in ellipsoid_indices:
    #     ex, ey, ez = create_ellipsoid_surface(est_positions[idx], pos_covs[idx], n_sigma=3.0)
    #     is_first = bool(idx == ellipsoid_indices[0])
    #     fig_3d.add_trace(go.Surface(
    #         x=ex, y=ey, z=ez,
    #         opacity=0.22,
    #         colorscale=[[0, "crimson"], [1, "crimson"]],
    #         showscale=False,
    #         name="Filter 3σ Uncertainty Ellipsoid" if is_first else None,
    #         showlegend=is_first,
    #     ))

    fig_3d.update_layout(
        title=dict(text="3D Trajectory: Ground Truth vs. IMU Propagation vs. MSCKF Estimate", x=0.02, y=0.96),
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

    # --- Figure 2: Position X, Y, Z & Filter ±3σ Uncertainty Cone Over Time ---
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
            name="Filter ±3σ Bound",
            showlegend=(ax_i == 0),
        ), row=row, col=1)

        fig_ts.add_trace(go.Scatter(
            x=times_sec, y=gt_positions[:, ax_i],
            mode="lines", name="Ground Truth",
            line=dict(color="black", width=2.5),
            showlegend=(ax_i == 0),
        ), row=row, col=1)

        fig_ts.add_trace(go.Scatter(
            x=times_sec, y=imu_positions[:, ax_i],
            mode="lines", name="IMU Propagated",
            line=dict(color="darkorange", width=2.0, dash="dash"),
            showlegend=(ax_i == 0),
        ), row=row, col=1)

        fig_ts.add_trace(go.Scatter(
            x=times_sec, y=est_positions[:, ax_i],
            mode="lines", name="MSCKF Estimate",
            line=dict(color="royalblue", width=2.5),
            showlegend=(ax_i == 0),
        ), row=row, col=1)

    fig_ts.update_xaxes(title_text="Time (s)", row=3, col=1)
    fig_ts.update_layout(
        title=dict(text="Position Estimates & Filter ±3σ Uncertainty vs. Ground Truth", x=0.02),
        autosize=True,
        width=1000,
        height=700,
        margin=dict(l=60, r=30, t=100, b=50),
        legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1.0),
    )
    fig_ts.show(config={"responsive": True})