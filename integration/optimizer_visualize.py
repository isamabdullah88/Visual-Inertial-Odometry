def pixels_to_normalized(pixels, K):
    """
    Converts pixel coordinates to normalized image coordinates using the camera intrinsic matrix.
    pixels: 2D point in pixel coordinates (numpy array of shape (2,))
    K: Camera intrinsic matrix (numpy array of shape (3, 3))
    Returns the normalized coordinates (numpy array of shape (2,))
    """
    u, v = pixels
    fx = K[0, 0]
    fy = K[1, 1]
    cx = K[0, 2]
    cy = K[1, 2]

    x_norm = (u - cx) / fx
    y_norm = (v - cy) / fy

    return np.array([x_norm, y_norm])


import numpy as np
import plotly.graph_objects as go
from camera.camera_state import CameraState


def visualize_scene_plotly(
    camstates: list[CameraState],
    K: np.ndarray,
    pixel_observations: list[np.ndarray],
    true_pos3d: np.ndarray,
    est_pos3d: np.ndarray,
    img_width: int = 640,
    img_height: int = 480,
    frustum_depth: float = 0.6,
):
    """
    Visualizes camera poses, 3D frustums, image planes with projected 2D pixels,
    projection rays, and true vs. estimated 3D landmark positions in Plotly.
    """
    fig = go.Figure()
    colors = ["#1f77b4", "#ff7f0e", "#2ca02c", "#9467bd", "#8c564b"]

    # Image plane corners in pixel space -> normalized space -> scaled to frustum_depth
    corners_px = np.array([
        [0, 0],
        [img_width, 0],
        [img_width, img_height],
        [0, img_height],
    ], dtype=np.float64)

    for idx, (cam, uv_px) in enumerate(zip(camstates, pixel_observations)):
        color = colors[idx % len(colors)]
        G_pos_C = cam.position.array
        C_G_R = cam.quaternion.rotationmat()
        G_C_R = C_G_R.T  # Camera-to-global rotation

        # 1. Camera center marker
        fig.add_trace(go.Scatter3d(
            x=[G_pos_C[0]], y=[G_pos_C[1]], z=[G_pos_C[2]],
            mode="markers+text",
            marker=dict(size=6, color=color),
            text=[f"Cam {cam.id}"],
            textposition="top center",
            name=f"Camera {cam.id}",
        ))

        # 2. Camera frustum wireframe & semi-transparent image plane
        corners_G = []
        for c_px in corners_px:
            c_norm = pixels_to_normalized(c_px, K)
            p_C = np.array([c_norm[0], c_norm[1], 1.0]) * frustum_depth
            corners_G.append(G_pos_C + G_C_R @ p_C)
        corners_G = np.array(corners_G)

        # Frustum edges (center to 4 corners + image border loop)
        edge_x, edge_y, edge_z = [], [], []
        for c_g in corners_G:
            edge_x += [G_pos_C[0], c_g[0], None]
            edge_y += [G_pos_C[1], c_g[1], None]
            edge_z += [G_pos_C[2], c_g[2], None]
        for k in range(4):
            c1, c2 = corners_G[k], corners_G[(k + 1) % 4]
            edge_x += [c1[0], c2[0], None]
            edge_y += [c1[1], c2[1], None]
            edge_z += [c1[2], c2[2], None]

        fig.add_trace(go.Scatter3d(
            x=edge_x, y=edge_y, z=edge_z,
            mode="lines",
            line=dict(color=color, width=2),
            showlegend=False,
        ))

        # Image plane mesh
        fig.add_trace(go.Mesh3d(
            x=corners_G[:, 0], y=corners_G[:, 1], z=corners_G[:, 2],
            i=[0, 0], j=[1, 2], k=[2, 3],
            color=color, opacity=0.15,
            showlegend=False,
        ))

        # 3. 2D pixel observation plotted on the 3D image plane
        uv_norm = pixels_to_normalized(uv_px, K)
        feat_on_plane_G = G_pos_C + G_C_R @ (np.array([uv_norm[0], uv_norm[1], 1.0]) * frustum_depth)
        fig.add_trace(go.Scatter3d(
            x=[feat_on_plane_G[0]], y=[feat_on_plane_G[1]], z=[feat_on_plane_G[2]],
            mode="markers",
            marker=dict(size=4, color=color, symbol="diamond"),
            name=f"Cam {cam.id} px ({uv_px[0]:.1f}, {uv_px[1]:.1f})",
        ))

        # 4. Projection ray from camera center to true 3D point
        fig.add_trace(go.Scatter3d(
            x=[G_pos_C[0], true_pos3d[0]],
            y=[G_pos_C[1], true_pos3d[1]],
            z=[G_pos_C[2], true_pos3d[2]],
            mode="lines",
            line=dict(color=color, width=1.5, dash="dash"),
            showlegend=False,
        ))

    # 5. True vs. Recovered 3D Point
    fig.add_trace(go.Scatter3d(
        x=[true_pos3d[0]], y=[true_pos3d[1]], z=[true_pos3d[2]],
        mode="markers+text",
        marker=dict(size=8, color="red", symbol="circle"),
        text=[f"True {np.round(true_pos3d, 3)}"],
        textposition="top center",
        name="True 3D Point",
    ))
    fig.add_trace(go.Scatter3d(
        x=[est_pos3d[0]], y=[est_pos3d[1]], z=[est_pos3d[2]],
        mode="markers+text",
        marker=dict(size=7, color="black", symbol="x"),
        text=[f"Est {np.round(est_pos3d, 3)}"],
        textposition="bottom center",
        name="Recovered 3D Point",
    ))

    fig.update_layout(
        title="Multi-View Camera Frustums, Image Projections & 3D Triangulation",
        scene=dict(
            xaxis_title="X (m)",
            yaxis_title="Y (m)",
            zaxis_title="Z (m)",
            aspectmode="data",
        ),
        margin=dict(l=0, r=0, b=0, t=40),
    )
    fig.show()
