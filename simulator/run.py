import numpy as np
import rerun as rr

from imu import IMUState, Position, Velocity, CovarianceMatrix, Bias
from core import AngularVelocity, LinearAcceleration
from .simulator import Simulator

from core import setup_logging
import logging

def run():
    setup_logging()
    logger = logging.getLogger(__name__)

    # dt = 0.005
    simulator = Simulator(numsamples=200, imu_rate=100, gt_rate=100)
    gtdata, imudata = simulator.generate("circle", radius=5.0)

    gtposs, gtquats = gtdata
    imuaccs, imuomegas = imudata

    rr.log("ground_truth/world_frame", rr.Transform3D(translation=simulator.G_pos, mat3x3=simulator.G_orientation.rotationmat()), 
            rr.TransformAxes3D(axis_length=0.5), static=True)
    

    dt = simulator.gt_dt()
    logger.info(f"Ground truth dt: {dt:.6f} s, IMU dt: {simulator.imu_dt():.6f} s")
    # timestamp = 0.0
    # for i in range(len(gtposs)):
    #     rr.set_time("time", duration=timestamp)
    #     rr.log("ground_truth/poses", rr.Transform3D(translation=gtposs[i], mat3x3=gtquats[i].rotationmat()), 
    #             rr.TransformAxes3D(axis_length=0.35))
    #     timestamp += dt

    initquat = gtquats[0]
    initvel = (gtposs[1] - gtposs[0]) * (1/dt)
    initvel = Velocity(initvel)
    initpos = Position(gtposs[0])
    initomegabias = Bias(np.array([0.0, 0.0, 0.0], dtype=np.float64))
    initaccbias = Bias(np.array([0.0, 0.0, 0.0], dtype=np.float64))
    initcov = CovarianceMatrix(np.eye(15, dtype=np.float64)*1e-15)

    imustate = IMUState(initquat, initvel, initpos, initomegabias, initaccbias, initcov)
    # state = State(imustate)

    # rr.log("estimated/imu_init", rr.Transform3D(translation=imustate.position.array, mat3x3=imustate.quaternion.rotationmat()), 
    #         rr.TransformAxes3D(axis_length=0.35), static=True)

    dt = simulator.imu_dt()
    timestamp = 0.0
    imu_tracks = []
    for i in range(1, len(imuaccs)):
        omega = AngularVelocity(imuomegas[i])
        acc = LinearAcceleration(imuaccs[i])
        logger.info(f"Angular rate: wx={omega.array[0]:.4f}, wy={omega.array[1]:.4f}, wz={omega.array[2]:.4f}")
        logger.info(f"Linear acceleration: ax={acc.array[0]:.4f}, ay={acc.array[1]:.4f}, az={acc.array[2]:.4f}")

        imustate.propagateIMU(dt, omega, acc)
        # imustate.propagateIMUCovariance(dt, omega, acc)

        rr.set_time("time", duration=timestamp)

        imu_tracks.append(imustate.position.array)
        rr.log("estimated/track", rr.LineStrips3D([imu_tracks], colors=[50, 220, 100], radii=0.0015))
        rr.log("estimated/imu_poses", rr.Transform3D(translation=imustate.position.array, mat3x3=imustate.quaternion.rotationmat()), 
                rr.TransformAxes3D(axis_length=0.25))

        rr.log("ground_truth/track", rr.LineStrips3D([gtposs[:i]], colors=[200, 220, 100], radii=0.0015))
        rr.log("ground_truth/poses", rr.Transform3D(translation=gtposs[i], mat3x3=gtquats[i].rotationmat()), 
                rr.TransformAxes3D(axis_length=0.35))

        timestamp += 0.1

        # Simple integration


if __name__ == "__main__":
    rr.init("ground_truth", spawn=True)

    run()
