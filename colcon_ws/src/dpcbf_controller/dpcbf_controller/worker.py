"""Single outstanding computation in a separate process; no ROS or actuators."""
from dataclasses import asdict, replace
import multiprocessing as mp
import platform
import queue
import signal
import time
import traceback


def dpcbf_wire_result(decision):
    """Reply for one DPCBFDecision. Same keys as the PLCBF reply, plus the full p/v/a reference.

    reference = p, v, a (ENU, net acceleration) of x_next, the model state one period ahead;
    target = that same a, so the published segment holds a constant (zero jerk) for the period.
    A softened (slack) QP is never certified; it is usable only as labelled recovery.
    """
    status = decision.status
    return dict(target=decision.target, reference=decision.reference, next_state=decision.next_state,
                accepted=bool(decision.accepted), certificate_valid=bool(decision.certificate_valid),
                recovery_active=bool(decision.recovery_active), status=status,
                admission_result={}, candidate_checks=[], timings=decision.timings)


def _run_dpcbf(cfg, model, dpcbf_config, reference_mode, incoming, outgoing, recording):
    """DPCBF-QP worker: every request starts from the measured 18-state (Vicon/EKF p, v; R from
    the selected attitude source) with omega carried from the previous published prediction."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        from .cpu import configure_compute_cpu
        cpu_placement = configure_compute_cpu()
        import jax
        import jaxlib
        import numpy as np
        from .core.dpcbf import DPCBFController
        controller = DPCBFController(cfg, model, dpcbf_config)
        from .persistent_reference import acceleration_target, select_reference_target
        # The counterfactual retains the same dynamics, integration and rotor bounds.
        nominal = (DPCBFController(cfg, model, replace(dpcbf_config, walls=False))
                   if reference_mode == 'persistent' else None)
        started = time.monotonic()
        controller.warmup()
        if nominal is not None:
            nominal.warmup()
        outgoing.put(dict(kind='ready', warmup_seconds=time.monotonic()-started,
            compilation_counts={}, profile=controller.metadata(), cpu_placement=cpu_placement,
            versions=dict(python=platform.python_version(), numpy=np.__version__,
                          jax=jax.__version__, jaxlib=jaxlib.__version__, dtype='float64')))
        while True:
            request = incoming.get()
            if request is None:
                return
            started = time.monotonic()
            decision = controller.compute(request['state'], request['goal'], request['obstacles'],
                                          model_state=request['model_state'])
            result = dpcbf_wire_result(decision)
            tracking = correction = proposal = raw_min = selected_min = None
            if nominal is not None:
                result['rotor_certificate_valid'] = decision.certificate_valid
                result['certificate_valid'] = False  # rotor-model certificate does not cover the adapted trajectory
                if decision.accepted:
                    baseline = nominal.compute(request['state'], request['goal'], np.empty((0, 7)),
                                               model_state=request['model_state'])
                    proposal, tracking, correction = acceleration_target(
                        cfg, dpcbf_config.rho_z, request['persistent_reference'], request['goal'],
                        decision.next_state, baseline.next_state)
                    target, raw_min, selected_min = select_reference_target(
                        request['persistent_reference'], proposal, request['obstacles'],
                        request['application_time']-request['source_time'], request['tracking_error'],
                        cfg, request['reference_tau'])
                    result['target'] = target
                    result['reference_recovery'] = selected_min < 0.
            processing = time.monotonic()-started
            result['timings'] = dict(decision.timings, rotor_seconds=decision.timings['total_seconds'],
                                     total_seconds=processing)
            recording.put_nowait(('row', 'decisions', dict(sequence=request['sequence'],
                generation=request['generation'], completed_monotonic=time.monotonic(),
                source_time=request['source_time'], application_time=request['application_time'],
                processing_seconds=processing, **asdict(decision),
                tracking_target=tracking, rotor_acceleration_correction=correction, proposed_target=proposal,
                proposed_path_clearance=raw_min, selected_path_clearance=selected_min,
                reference_acceleration_target=result['target'] if decision.accepted else None)))
            outgoing.put(dict(kind='result', sequence=request['sequence'], generation=request['generation'],
                result=result, source_time=request['source_time'],
                application_time=request['application_time'], processing_seconds=processing,
                completed_monotonic=time.monotonic()))
    except Exception:
        outgoing.put(dict(kind='error', error=traceback.format_exc()))


class ControlWorker:
    def __init__(self, cfg, model, dpcbf_config, recording, reference_mode='prediction'):
        ctx = mp.get_context('spawn')
        self.incoming, self.outgoing = ctx.Queue(maxsize=1), ctx.Queue(maxsize=2)
        args = (cfg, model, dpcbf_config, reference_mode, self.incoming, self.outgoing, recording)
        self.process = ctx.Process(target=_run_dpcbf, args=args, name='dpcbf-numerics', daemon=True)
        self.busy = False
        self.process.start()

    def submit(self, request):
        if self.busy:
            raise RuntimeError('Previous DPCBF job has not completed')
        self.incoming.put_nowait(request)
        self.busy = True

    def poll(self):
        try:
            result = self.outgoing.get_nowait()
            if result['kind'] in ('result', 'error'):
                self.busy = False
            return result
        except queue.Empty:
            return None

    def close(self):
        if self.process.is_alive():
            try:
                self.incoming.put_nowait(None)
            except queue.Full:
                pass
            self.process.join(timeout=1.)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(timeout=2.)
        self.incoming.close()
        self.outgoing.close()
