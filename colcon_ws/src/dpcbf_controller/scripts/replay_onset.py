"""Offline paired replay of the legacy wire output and the persistent reference.

Uses the recorded state, body-rate history, goal, obstacles and publication clock
on both sides. No ROS initialization, publisher or simulated aircraft is involved.
"""
import argparse
import csv
from dataclasses import replace
import json
from pathlib import Path

import numpy as np

from dpcbf_controller.core.affine_plcbf import AffineProfile
from dpcbf_controller.core.config import ExperimentConfig, VehicleConfig, ControllerConfig
from dpcbf_controller.core.dpcbf import DPCBFController, dpcbf_config_from_mapping
from dpcbf_controller.core.plcbf import PLCBFConfig
from dpcbf_controller.core.reference import ReferenceSegment, reference_at
from dpcbf_controller.persistent_reference import acceleration_target, select_reference_target
from dpcbf_controller.publication import proposed_segment
from dpcbf_controller.setpoint_guard import check_segment, wire_position


def rows(path):
    with path.open(newline='') as handle:
        yield from csv.DictReader(handle)


def replay(run, seconds):
    meta = json.loads((run/'metadata.json').read_text())
    config = PLCBFConfig(**meta['controller'])
    rotor_config = dpcbf_config_from_mapping(meta['dpcbf'])
    model = ExperimentConfig(vehicle=VehicleConfig(**meta['model']['vehicle']),
                             controller=ControllerConfig(**meta['model']['controller']))
    solver = DPCBFController(config, model, rotor_config)
    baseline = DPCBFController(config, model, replace(rotor_config, walls=False))
    tau = AffineProfile().reference_tau
    start = meta['mission_start_monotonic']
    requests = {int(row['sequence']): row for row in rows(run/'requests.csv')}
    publication_file, = (run/'publisher').glob('*/publications.csv')
    original, fixed, times, holds = [], [], [], []
    segment = None
    compared = 0
    for pub in rows(publication_file):
        now = float(pub['monotonic'])
        if now-start > seconds:
            break
        north = json.loads(pub['acceleration_ned'])[0]
        original.append(north)
        times.append(now-start)
        if segment is None:
            ref = np.asarray(json.loads(pub['reference_enu']))
            if not pub['hold_reason'] or np.any(ref[3:]):
                raise ValueError('Expected the recorded initial position hold')
            segment = ReferenceSegment(ref, np.zeros(3), now, tau)
        elif pub['hold_reason']:
            holds.append((now-start, pub['hold_reason']))
            segment = ReferenceSegment(np.r_[wire_position(segment.reference[:3], config), np.zeros(6)], np.zeros(3), now, tau)
        else:
            req = requests[int(pub['sequence'])]
            state, goal, obstacles = (np.asarray(json.loads(req[key])) for key in ('state', 'goal', 'obstacles'))
            previous_state = json.loads(req['model_state']) if req['model_state'] else None
            decision = solver.compute(state, goal, obstacles, model_state=previous_state)
            np.testing.assert_allclose(decision.reference, json.loads(pub['reference_enu']), atol=1e-6, rtol=0)
            compared += 1
            nominal = baseline.compute(state, goal, np.empty((0, 7)), model_state=previous_state)
            source, application = float(req['source_time']), float(req['application_time'])
            ref = reference_at(segment, application)
            tracking_error = np.linalg.norm(state[:3]-reference_at(segment, source)[:3])
            proposal, _, _ = acceleration_target(config, rotor_config.rho_z, ref, goal,
                                                 decision.next_state, nominal.next_state)
            target, _, _ = select_reference_target(ref, proposal, obstacles, application-source,
                                                   tracking_error, config, tau)
            try:
                candidate = proposed_segment('persistent', segment,
                    dict(target=target, obstacles=obstacles, obstacle_epoch=source), now, config)
                check_segment(candidate, config.dt, config)
                segment = candidate
            except ValueError as error:
                holds.append((now-start, str(error)))
                segment = ReferenceSegment(np.r_[wire_position(segment.reference[:3], config), np.zeros(6)], np.zeros(3), now, tau)
        fixed.append(segment.reference.copy())
    if compared < 2:
        raise ValueError('The replay interval must include at least two accepted rotor predictions')
    fixed = np.asarray(fixed)
    onset = np.asarray(times) <= 1.
    return dict(replayed_predictions=compared, elapsed_s=times[-1],
                first_two_recorded_north_m_s2=original[1:3],
                historical_max_first_second_north_step_m_s2=float(np.max(np.abs(np.diff(np.asarray(original)[onset])))),
                fixed_max_first_second_north_step_m_s2=float(np.max(np.abs(np.diff(fixed[onset, 7])))),
                fixed_min_reference_altitude_m=float(fixed[:, 2].min()),
                fixed_final_reference_altitude_m=float(fixed[-1, 2]), holds=holds)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='extracted unstable-run directory containing metadata.json')
    parser.add_argument('--seconds', type=float, default=2.5, help='seconds from recorded mission start')
    args = parser.parse_args()
    print(json.dumps(replay(args.run, args.seconds), indent=2))
