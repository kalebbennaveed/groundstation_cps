"""Compiled execution of the source observer's identical RK4/SVD plant step.

This accelerates the observer, not the PLCBF kernels. No state, force, motor,
RK4 stage, SVD projection or integration step is removed. Float64 parity with
core.dynamics.Quadrotor is tested on rotating, translating, unequal-rotor states.
"""
import jax
import jax.numpy as jnp
import numpy as np
from .core.dynamics import Quadrotor, rigid_body_derivative
from .core.types import State

jax.config.update('jax_enable_x64', True)


class CompiledObserverPlant(Quadrotor):
    def __init__(self, vehicle, wind, external_force):
        super().__init__(vehicle, wind, external_force)
        allocation = jnp.asarray(self.allocation)
        wind, external_force = jnp.asarray(self.wind), jnp.asarray(self.external_force)
        def derivative(x, command):
            return rigid_body_derivative(x, command, vehicle, allocation, wind, external_force, xp=jnp)
        @jax.jit
        def step(x, command, dt):
            k1 = derivative(x, command)
            k2 = derivative(x+dt*k1/2, command)
            k3 = derivative(x+dt*k2/2, command)
            k4 = derivative(x+dt*k3, command)
            result = x+dt*(k1+2*k2+2*k3+k4)/6
            u, _, vt = jnp.linalg.svd(result[6:15].reshape(3,3), full_matrices=False)
            correction = jnp.diag(jnp.array([1., 1., jnp.linalg.det(u@vt)]))
            return result.at[6:15].set((u@correction@vt).ravel())
        self.compiled_step = step
        speed = np.sqrt(vehicle.mass*vehicle.gravity/(4*vehicle.thrust_coefficient))
        q = np.r_[np.zeros(6), np.eye(3).ravel(), np.zeros(3), np.full(4,speed)]
        np.asarray(step(q, np.full(4,speed), np.float64(.005)))  # Before readiness.

    def step(self, state, command, dt):
        return State.unpack(np.asarray(self.compiled_step(state.pack(), np.asarray(command, dtype=np.float64), np.float64(dt))).copy())
