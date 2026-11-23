import pandas as pd
import plotly.graph_objects as go

def plot_3d_trajectory(data, fig):
    # fig = go.Figure()
    fig.add_trace(go.Scatter3d(
        x=data[columns[1]],
        y=data[columns[2]],
        z=data[columns[3]],
        mode='lines',
        text=data[columns[0]],
        line=dict(color="RoyalBlue", width=4),
        # hovertemplate='Time: %{text}<br>X: %{x:.2f}<br>Y: %{y:.2f}<br>Z: %{z:.2f}',
    ))

    fig.show()

gt_path = "../Datasets/machine_hall/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv"
imu_path = "../Datasets/machine_hall/MH_01_easy/mav0/imu0/data.csv"

gtdata = pd.read_csv(gt_path)
imudata = pd.read_csv(imu_path)

print(gtdata.head())
columns = gtdata.columns

fig = go.Figure()
plot_3d_trajectory(gtdata, fig)