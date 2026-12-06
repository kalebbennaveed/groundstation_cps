"""Keep the numerical worker on a fast physical core on heterogeneous Linux CPUs.

This changes OS placement only, never controller arithmetic or sampling. The
parent ROS process and other applications retain their existing affinity.
"""
import os
from pathlib import Path


def configure_compute_cpu():
    requested = os.environ.get('PLCBF_COMPUTE_CPU', 'auto')
    if not hasattr(os, 'sched_getaffinity'):
        return dict(requested=requested, selected=None, reason='affinity_unavailable')
    allowed = sorted(os.sched_getaffinity(0))
    selected, reason = None, 'unrestricted'
    if requested not in ('auto', 'none'):
        selected = int(requested)
        if selected not in allowed:
            raise ValueError('PLCBF_COMPUTE_CPU is outside the allowed CPU set')
        reason = 'explicit'
    elif requested == 'auto':
        frequencies, primaries = {}, []
        for cpu in allowed:
            root = Path('/sys/devices/system/cpu')/('cpu%d' % cpu)
            try:
                frequencies[cpu] = int((root/'cpufreq/cpuinfo_max_freq').read_text())
                siblings = (root/'topology/thread_siblings_list').read_text().strip()
                primary = int(siblings.split(',')[0].split('-')[0])
                if cpu == primary or primary not in allowed:
                    primaries.append(cpu)
            except (OSError, ValueError):
                continue
        if frequencies and max(frequencies.values()) > 1.15*min(frequencies.values()):
            fastest = max(frequencies.values())
            choices = [cpu for cpu in primaries if frequencies.get(cpu) == fastest]
            if choices:
                selected, reason = max(choices), 'heterogeneous_cpu_fast_core'
    if selected is not None:
        os.sched_setaffinity(0, {selected})
    return dict(requested=requested, selected=selected, allowed_before=allowed, reason=reason)

