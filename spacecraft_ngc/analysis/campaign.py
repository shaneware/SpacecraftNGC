"""
Running many simulations: process workers, reproducible seeds, compact records.

Processes, not threads.  The simulation is pure Python and numpy; CPython's global
interpreter lock lets only one thread run Python at a time, so threads give no speedup
on this work.  Separate processes each have their own interpreter and run truly in
parallel, at the cost of starting each one (an import of the package, ~1 s) and of
sending arguments and results between processes by pickling them.  So a worker returns
a compact `RunRecord` (the few time series and numbers a campaign needs), not a whole
SimResult.

Seeds.  The campaign seed is split with numpy's SeedSequence.spawn: run i always gets
the same child stream, whichever worker runs it and in whatever order.  A campaign is
therefore repeatable from its seed alone, and adding runs keeps the earlier ones.

On Windows a new process re-imports the main module, so a program that starts a
campaign must guard its entry point with `if __name__ == '__main__':` (main.py does).

One BLAS thread per worker.  numpy's linear algebra library (OpenBLAS) starts a thread per
core in every process.  With a worker per core that is cores² threads competing for the
cores, and the matrices here are 3×3 to 6×6, too small for threads to help.  The library
reads its thread count when it loads, so it is set in the environment the workers inherit.
"""

import os
from contextlib import contextmanager
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass
from typing import Callable

import numpy as np

from ..simulation import SimResult


def default_workers() -> int:
    """All cores but one: the GUI (or the shell) stays responsive."""
    return max(1, (os.cpu_count() or 2) - 1)


def child_seeds(seed: int, n: int) -> list[np.random.SeedSequence]:
    return np.random.SeedSequence(seed).spawn(n)


def run_parallel(fn: Callable, jobs: list, workers: int = 0,
                 progress: Callable[[int, int], None] = None) -> list:
    """[fn(job) for job in jobs], in order, across `workers` processes (0: default_workers()).
    fn must be a module-level function and every job picklable.  One worker runs in this process."""
    workers = workers or default_workers()
    out = [None] * len(jobs)
    if workers == 1 or len(jobs) == 1:
        for i, job in enumerate(jobs):
            out[i] = fn(job)
            if progress:
                progress(i + 1, len(jobs))
        return out
    with _single_threaded_children(), ProcessPoolExecutor(max_workers=min(workers, len(jobs))) as pool:
        futures = {pool.submit(fn, job): i for i, job in enumerate(jobs)}
        for done, future in enumerate(as_completed(futures), start=1):
            out[futures[future]] = future.result()
            if progress:
                progress(done, len(jobs))
    return out


_THREAD_VARS = ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')


@contextmanager
def _single_threaded_children():
    """Processes started inside this block load their BLAS with one thread."""
    old = {k: os.environ.get(k) for k in _THREAD_VARS}
    os.environ.update({k: '1' for k in _THREAD_VARS})
    try:
        yield
    finally:
        for k, v in old.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v


@dataclass
class RunRecord:
    """What a campaign keeps of one run."""
    metrics: dict
    t: np.ndarray
    angle_error: np.ndarray        # deg
    omega: np.ndarray              # |ω|, rad/s
    power: np.ndarray              # solar power fraction
    soc: np.ndarray                # battery state of charge
    knowledge: np.ndarray          # deg: estimated − true attitude
    nees: np.ndarray               # attitude NEES at each sample; NaN without a covariance
    sun_safe_s: float = np.nan     # first entry to SUN_SAFE (mission runs)

    @classmethod
    def of(cls, r: SimResult) -> 'RunRecord':
        from ..consistency import consistency
        from ..fsw.messages import AdcsMode, FswEvent
        nees = np.full(len(r.t), np.nan)
        c = consistency(r)
        if c is not None:
            nees[np.searchsorted(r.t, c.t)] = c.nees_attitude
        entered = [t for t, k, a, _ in r.events if k == FswEvent.ADCS_MODE and a == AdcsMode.SUN_SAFE]
        return cls(r.metrics(), r.t, r.angle_error_hist, np.linalg.norm(r.omega_hist, axis=1), r.power_hist,
                   r.soc_hist, r.knowledge_error_deg, nees, entered[0] if entered else np.nan)


def simulate(job) -> RunRecord:
    """Worker: (SimConfig, SeedSequence) → RunRecord."""
    from ..simulation import run_simulation
    cfg, seed = job
    return RunRecord.of(run_simulation(cfg, rng=np.random.default_rng(seed)))
