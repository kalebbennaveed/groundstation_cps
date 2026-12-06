"""PX4 frame conversion helpers."""
import numpy as np
from .observer import quaternion_rotation

NED_TO_ENU = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
FRD_TO_FLU = np.diag([1., -1., -1.])


def attitude_enu_flu(q_wxyz):
    """PX4 q rotates FRD body to NED world. Change both bases for the model."""
    q = np.asarray(q_wxyz)
    if q.shape != (4,):
        raise ValueError('VehicleAttitude.q must have four elements')
    rotation = quaternion_rotation(q[[1, 2, 3, 0]])
    return NED_TO_ENU @ rotation @ FRD_TO_FLU


def rotation_and_rates(q_wxyz, rates_frd):
    return attitude_enu_flu(q_wxyz), FRD_TO_FLU @ np.asarray(rates_frd)

