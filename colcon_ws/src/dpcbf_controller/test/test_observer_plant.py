import numpy as np
from dpcbf_controller.core.config import VehicleConfig
from dpcbf_controller.core.dynamics import Quadrotor
from dpcbf_controller.core.types import State
from dpcbf_controller.observer import so3_exp, PersistentObserver
from dpcbf_controller.observer_plant import CompiledObserverPlant


def test_compiled_observer_plant_preserves_all_rk4_stages_and_so3_projection():
    cfg = VehicleConfig()
    rng = np.random.default_rng(23)
    wind, force = np.array([.2,-.1,.05]), np.array([.02,-.03,.01])
    original, compiled = Quadrotor(cfg,wind,force), CompiledObserverPlant(cfg,wind,force)
    for _ in range(50):
        state = State(rng.normal(size=3), rng.normal(size=3), so3_exp(rng.normal(size=3)),
                      rng.normal(size=3), rng.uniform(600,1400,4))
        command = rng.uniform(0,cfg.max_motor_speed,4)
        dt = rng.uniform(.0001,.005)
        expected = original.step(state,command,dt).pack()
        actual = compiled.step(state,command,dt).pack()
        np.testing.assert_allclose(actual, expected, rtol=2e-12, atol=2e-12)
    assert compiled.compiled_step._cache_size() == 1


def test_complete_persistent_observer_matches_original_with_motor_history():
    cfg = VehicleConfig()
    original, compiled = PersistentObserver(cfg), PersistentObserver(cfg)
    compiled._plant = CompiledObserverPlant(cfg,np.zeros(3),np.zeros(3))
    for observer in (original,compiled):
        observer.update_pv([0.,0.,2.], [.2,-.1,.05], 1., acceleration=[.1,.2,-.1])
        observer.update_pose([0.,0.,2.],so3_exp([.03,-.05,.1]),1.)
        observer.update_rates([.1,-.2,.05],1.)
        observer.set_held_reference([0.,0.,2.,0.,0.,0.,.2,-.1,.05],1.)
        observer.update_motor_command([850,900,920,890],1.)
        observer.update_motor_command([870,910,905,895],1.01)
        observer.update_motor_command([880,930,915,885],1.02)
    before, after = original.snapshot(1.035), compiled.snapshot(1.035)
    assert before.quality == after.quality
    np.testing.assert_allclose(after.state,before.state,rtol=2e-11,atol=2e-11)
