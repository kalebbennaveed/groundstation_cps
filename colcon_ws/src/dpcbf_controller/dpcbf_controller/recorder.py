"""Lossless queued CSV recording outside the control callback process."""
import csv
from datetime import datetime, timezone
import json
import multiprocessing as mp
from pathlib import Path
import queue
import signal
import time
import traceback
import uuid

import numpy as np


def json_default(value):
    if hasattr(value, 'tolist'):
        return value.tolist()
    raise TypeError(type(value).__name__)


def _writer(path, incoming, errors, flushed):
    # The parent handles Ctrl-C and drains queues before stopping children.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    files, writers = {}, {}
    last_flush = time.monotonic()
    try:
        while True:
            try:
                entry = incoming.get(timeout=.5)
            except queue.Empty:
                entry = ('flush_periodic',)
            kind = entry[0]
            if kind == 'row':
                _, name, data = entry
                if name not in files:
                    handle = (Path(path)/(name+'.csv')).open('w', newline='')
                    files[name] = handle
                    writers[name] = csv.DictWriter(handle, fieldnames=list(data))
                    writers[name].writeheader()
                encoded = {k: json.dumps(v, default=json_default) if isinstance(v, (list, tuple, dict, np.ndarray)) else v for k, v in data.items()}
                writers[name].writerow(encoded)
            if kind != 'row' or time.monotonic()-last_flush >= 1.:
                for handle in files.values():
                    handle.flush()
                last_flush = time.monotonic()
            if kind == 'flush':
                flushed.set()
            if kind == 'close':
                break
    except Exception:
        errors.put(traceback.format_exc())
    finally:
        for handle in files.values():
            handle.close()
        flushed.set()


class Recorder:
    def __init__(self, root, metadata):
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')
        self.path = Path(root).expanduser()/(stamp+'_'+uuid.uuid4().hex[:8])
        self.path.mkdir(parents=True, exist_ok=False)
        self.count = 0
        self.total_ms = self.max_ms = 0.
        self.total_worker_ms = self.max_worker_ms = 0.
        self.total_cycle_ms = self.max_cycle_ms = 0.
        self.misses = 0
        self.worker_misses = self.budget_misses = 0
        self.last_timing = None
        self.metadata = metadata
        self.save_metadata()
        ctx = mp.get_context('spawn')
        self.incoming, self.errors = ctx.Queue(maxsize=1024), ctx.Queue()
        self.flushed = ctx.Event()
        self.process = ctx.Process(target=_writer, args=(str(self.path), self.incoming, self.errors, self.flushed), name='plcbf-csv', daemon=True)
        self.process.start()
        self.closed = False

    def save_metadata(self):
        (self.path/'metadata.json').write_text(json.dumps(self.metadata, indent=2, default=json_default)+'\n')

    def check(self):
        try:
            error = self.errors.get_nowait()
        except queue.Empty:
            if not self.process.is_alive() and not self.closed:
                raise RuntimeError('CSV recorder process stopped')
        else:
            raise RuntimeError('CSV recording failed: '+error)

    def row(self, name, data):
        self.check()
        try:
            self.incoming.put_nowait(('row', name, data))
        except queue.Full:
            raise RuntimeError('CSV queue is full; refusing to discard experiment data')

    def timing(self, sequence, compute_ms, cycle_ms, period_ms, *, worker_ms,
               available_ms, compute_budget_ms, worker_late, generation):
        self.count += 1
        self.total_ms += compute_ms
        self.max_ms = max(self.max_ms, compute_ms)
        self.total_worker_ms += worker_ms
        self.max_worker_ms = max(self.max_worker_ms, worker_ms)
        self.total_cycle_ms += cycle_ms
        self.max_cycle_ms = max(self.max_cycle_ms, cycle_ms)
        self.misses += int(cycle_ms > available_ms)
        self.worker_misses += int(worker_late)
        self.budget_misses += int(worker_ms > compute_budget_ms)
        self.last_timing = dict(sequence=sequence, generation=generation, compute_ms=compute_ms,
            worker_ms=worker_ms, request_to_result_ms=cycle_ms, callback_ms=cycle_ms,
            period_ms=period_ms, available_ms=available_ms, compute_budget_ms=compute_budget_ms,
            worker_deadline_miss=worker_late, deadline_miss=cycle_ms > available_ms,
            compute_budget_exceeded=worker_ms > compute_budget_ms)
        self.row('timing', self.last_timing)

    def timing_summary(self):
        return dict(samples=self.count,
            mean_compute_ms=self.total_ms/self.count if self.count else 0.,
            max_compute_ms=self.max_ms,
            mean_worker_ms=self.total_worker_ms/self.count if self.count else 0.,
            max_worker_ms=self.max_worker_ms,
            mean_request_to_result_ms=self.total_cycle_ms/self.count if self.count else 0.,
            max_request_to_result_ms=self.max_cycle_ms,
            callback_deadline_misses=self.misses, worker_deadline_misses=self.worker_misses,
            compute_budget_exceeded=self.budget_misses)

    def flush(self):
        self.check()
        self.flushed.clear()
        self.incoming.put(('flush',), timeout=5.)
        if not self.flushed.wait(timeout=5.):
            raise RuntimeError('CSV recorder did not flush')
        self.check()

    def close(self):
        if self.closed:
            return
        self.metadata['timing_summary'] = self.timing_summary()
        self.save_metadata()
        if self.process.is_alive():
            self.incoming.put(('close',), timeout=5.)
            self.process.join(timeout=5.)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(timeout=2.)
                raise RuntimeError('CSV recorder failed to finish; run may be incomplete')
        self.closed = True
        self.check()
        self.incoming.close()
        self.errors.close()
