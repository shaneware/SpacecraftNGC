"""
Runs an analysis in its own process, so the page stays live and Stop really stops.

The worker posts (fraction, status) progress messages and finally the result (or the error)
on a queue.  `poll()` drains the queue without blocking.  `cancel()` kills the worker and
every process it started (Monte Carlo campaigns run their own pool), found through psutil.
"""

from __future__ import annotations

import multiprocessing as mp
import queue
import time
import traceback
from dataclasses import dataclass, field

import psutil


def _work(q, analysis, cfg):
    """Worker process body: the analysis, with progress on `q`."""
    def progress(frac, status=None):
        q.put(('progress', float(frac), status))
    try:
        if cfg.fsw_target == 'cpp':
            from ..fsw.cpp import executable
            progress(0.0, 'Checking the C++ flight-software build (the first build downloads Eigen and '
                          'GoogleTest and takes a few minutes)…')
            executable()
        q.put(('done', analysis.run(cfg, progress), None))
    except Exception as e:                          # a worker's exception would otherwise vanish
        q.put(('error', f'{type(e).__name__}: {e}', traceback.format_exc()))


@dataclass
class RunState:
    """What the page shows about the run in progress (or the last one)."""
    running: bool = False
    fraction: float = 0.0
    status: str = ''
    started: float = 0.0
    analysis: object = None
    result: object = None
    error: str | None = None
    detail: str | None = None
    history: list = field(default_factory=list)     # (time, fraction) for the time-left estimate

    @property
    def elapsed(self) -> float:
        return time.monotonic() - self.started if self.started else 0.0

    def remaining(self) -> float | None:
        """Seconds left, from the progress rate over the last ten updates (None: too early)."""
        if len(self.history) < 3 or self.fraction <= 0.02:
            return None
        (t0, f0), (t1, f1) = self.history[max(0, len(self.history) - 10)], self.history[-1]
        if f1 <= f0:
            return None
        return (1.0 - f1) * (t1 - t0) / (f1 - f0)


class RunManager:
    """One run at a time for one user."""

    def __init__(self):
        self.state = RunState()
        self._proc = None
        self._q = None

    def start(self, analysis, cfg, status: str = ''):
        if self.state.running:
            raise RuntimeError('a run is already in progress')
        ctx = mp.get_context('spawn')
        self._q = ctx.Queue()
        self._proc = ctx.Process(target=_work, args=(self._q, analysis, cfg), daemon=False)
        self.state = RunState(running=True, status=status, started=time.monotonic(), analysis=analysis)
        self._proc.start()

    def poll(self) -> str | None:
        """Drain messages; returns 'done', 'error' or None (still running, or idle)."""
        s = self.state
        if not s.running:
            return None
        alive = self._proc.is_alive()
        try:
            while True:
                # A worker that has exited may still have its result in the pipe (a large result
                # takes a while to read), so wait for it then; while it runs, never block.
                kind, a, b = self._q.get(timeout=10) if not alive else self._q.get_nowait()
                if kind == 'progress':
                    s.fraction = a
                    s.history.append((time.monotonic(), a))
                    if b:
                        s.status = b
                elif kind == 'done':
                    s.result, s.fraction, s.running = a, 1.0, False
                    self._reap()
                    return 'done'
                else:
                    s.error, s.detail, s.running = a, b, False
                    self._reap()
                    return 'error'
        except queue.Empty:
            pass
        if not alive:                                 # died without a word (killed, out of memory)
            s.running, s.error = False, f'The run stopped unexpectedly (exit code {self._proc.exitcode}).'
            self._reap()
            return 'error'
        return None

    def cancel(self):
        if not self.state.running:
            return
        _kill_tree(self._proc.pid)
        self.state.running, self.state.status = False, 'Stopped.'
        self._reap()

    def _reap(self):
        if self._proc is not None:
            self._proc.join(timeout=2)
        self._proc = None


def _kill_tree(pid: int):
    """Kill a process and its descendants (only processes this run started)."""
    try:
        parent = psutil.Process(pid)
    except psutil.NoSuchProcess:
        return
    procs = parent.children(recursive=True) + [parent]
    for p in procs:
        try:
            p.kill()
        except psutil.NoSuchProcess:
            pass
    psutil.wait_procs(procs, timeout=3)
