"""Slot-scoped publication state; no ROS, plant, solver, or clock mapping."""
import numpy as np
from .core.reference import ReferenceSegment, activate_target
from .persistent_reference import path_clearance, sphere_centers
from .setpoint_guard import check_segment, wire_position


def proposed_segment(mode, previous, packet, now, config):
    if mode == 'persistent':
        target = np.asarray(packet.get('target'), dtype=float)
        if target.shape != (3,) or not np.isfinite(target).all() or np.any(np.abs(target) > config.acceleration_limits):
            raise ValueError('Invalid bounded DPCBF reference target')
        segment = activate_target(previous, target, now)
        obs = np.asarray(packet.get('obstacles'), dtype=float)
        epoch = packet.get('obstacle_epoch')
        if obs.ndim != 2 or obs.shape[1:] != (7,):
            if obs.shape == (0,):  # JSON represents an empty (0, 7) array as []
                obs = obs.reshape(0, 7)
            else:
                raise ValueError('Missing or malformed DPCBF obstacle snapshot')
        if epoch is None or not np.isfinite(epoch) or epoch > now or not np.isfinite(obs).all():
            raise ValueError('Invalid obstacle snapshot for the reference segment')
        if len(obs):
            if np.any(obs[:, 3] < 0.) or np.any(2*obs[:, 3:4] >= np.subtract(config.bounce_upper, config.bounce_lower)):
                raise ValueError('Invalid reflecting sphere radius')
            times = np.linspace(0., config.dt, 1+int(np.ceil(config.dt/.005)))
            centers = sphere_centers(obs, times+(now-epoch), config)
            clearance = path_clearance(segment.reference, target[None, :], times, previous.tau,
                                       centers, obs, config)
            if not np.isfinite(clearance).all() or clearance.min() < 0.:
                raise ValueError('Persistent reference would approach a lab boundary or virtual obstacle')
        return segment
    if mode != 'prediction':
        raise ValueError('Unknown DPCBF reference mode')
    if packet.get('reference') is None:
        raise ValueError('DPCBF result has no predicted p/v/a reference')
    reference = np.asarray(packet['reference'], dtype=float)
    return ReferenceSegment(reference, reference[6:9], now, previous.tau)


class PublicationState:
    def __init__(self, config, period, tau, max_lateness, reference_mode='prediction'):
        self.reference_mode = reference_mode
        self.config, self.period, self.tau = config, period, tau
        self.max_lateness = max_lateness
        self.epoch = self.publication_id = 0
        self.allowed = self.enabled = False
        self.candidate = None
        self.reason = ''
        self.force_hold = False

    def gui(self, start):
        if start and (self.enabled or self.allowed):
            return
        self.epoch += 1
        self.allowed = bool(start)
        self.enabled = False
        self.candidate = None

    def start(self, epoch, position, now):
        if epoch != self.epoch or not self.allowed or self.enabled:
            return False
        self.position = wire_position(position, self.config)
        self.segment = ReferenceSegment(np.r_[self.position, np.zeros(6)], np.zeros(3), now, self.tau)
        self.enabled = True
        self.allowed = False  # One admission per explicit GUI click.
        self.next_publication = now
        self.reason = 'waiting for first DPCBF result'
        self.force_hold = True
        return True

    def stop(self, epoch):
        if epoch == self.epoch:
            self.enabled = self.allowed = False
            self.candidate = None

    def offer(self, packet, now):
        if (not self.enabled or self.force_hold or packet['epoch'] != self.epoch or
                packet['base_publication'] != self.publication_id or
                packet['application_time'] != self.next_publication or now >= self.next_publication):
            return False
        self.candidate = packet
        return True

    def hold(self, epoch, reason):
        if epoch == self.epoch:
            self.candidate = None
            self.reason = reason
            self.force_hold = True

    def prepare(self, now):
        """Return the next sample; commit only once the ROS publication succeeds."""
        packet, reason = self.candidate, self.reason
        segment = None
        try:
            if packet is None:
                raise ValueError(reason or 'DPCBF result unavailable at publication deadline')
            if now-self.next_publication > self.max_lateness:
                raise ValueError('DPCBF application event late; discarding prediction')
            segment = proposed_segment(self.reference_mode, self.segment, packet, now, self.config)
            check_segment(segment, self.period, self.config)
            reason = ''
        except (ValueError, RuntimeError, ArithmeticError) as error:
            reason = str(error)
            segment = ReferenceSegment(np.r_[self.position, np.zeros(6)], np.zeros(3), now, self.tau)
            packet = None
        return segment, packet, reason

    def commit(self, segment, now):
        self.segment = segment
        self.position = wire_position(segment.reference[:3], self.config)
        self.publication_id += 1
        self.candidate = None
        self.reason = ''
        self.force_hold = False
        while self.next_publication <= now:
            self.next_publication += self.period
