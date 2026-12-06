from dataclasses import replace
import numpy as np
import pytest
from dpcbf_controller.lab import original_lab_control
from dpcbf_controller.core.reference import ReferenceSegment
from dpcbf_controller.setpoint_guard import wire_position, check_segment


def test_lab_wire_position_and_strict_height():
    cfg = original_lab_control()
    np.testing.assert_allclose(wire_position([-2.53, -1.5, 6.5], cfg), [-2.53, -1.5, 6.5], atol=1e-6)
    for p in ([20., -1.5, 6.5], [-2.53,-1.5,4.99], [-2.53,-1.5,8.01], [float('nan'),0,6.5]):
        with pytest.raises(ValueError):
            wire_position(p, cfg)


def test_float32_rounding_cannot_cross_wall():
    cfg = replace(original_lab_control(), flight_polygon=(), flight_lower=(-1.,-1.,5.),
                  flight_upper=(1.-1e-9,1.,8.))
    with pytest.raises(ValueError):
        wire_position([1.-2e-9, 0., 6.5], cfg)


def test_reference_curve_cannot_exit_and_reenter_between_endpoints():
    cfg = replace(original_lab_control(), flight_polygon=(), flight_lower=(-1.,-1.,5.), flight_upper=(1.,1.,8.))
    # Constant a=-800 turns v=20 around: endpoints x=.9 but interior x=1.15.
    segment = ReferenceSegment(np.array([.9,0.,6.5,20.,0.,0.,-800.,0.,0.]), np.array([-800.,0.,0.]),0.)
    with pytest.raises(ValueError):
        check_segment(segment,.05,cfg)
    check_segment(ReferenceSegment(np.array([0.,0.,6.5,0.,0.,0.,0.,0.,0.]), np.zeros(3),0.),.05,cfg)


def test_concave_wall_is_checked():
    cfg = replace(original_lab_control(), flight_lower=(-3.,-3.,5.), flight_upper=(3.,3.,8.),
        flight_polygon=((-3.,-3.),(3.,-3.),(3.,3.),(0.,0.),(-3.,3.)))
    with pytest.raises(ValueError):
        wire_position([0.,1.,6.5],cfg)
