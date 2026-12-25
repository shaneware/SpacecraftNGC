"""
The C++ flight software (fsw_cpp/): build it, and run it as a separate process.

    python -m spacecraft_ngc.fsw.cpp build            # configure + compile (first run downloads Eigen, GoogleTest)
    python -m spacecraft_ngc.fsw.cpp test             # compile + run the C++ unit tests
    python -m spacecraft_ngc.fsw.cpp bench            # time one step through the pipe

The C++ is compiled for Linux: natively on Linux or a Raspberry Pi, and inside WSL on
Windows.  The simulation talks to the `ngc_fsw` process over its stdin/stdout with the
ICD's stream framing (each message preceded by its u16 id), so the flight software is a
program of its own, as on the flight computer, and only the transport changes for
processor-in-the-loop tests.
"""

import hashlib
import shutil
import struct
import subprocess
import sys
import threading
import time
import weakref
from pathlib import Path

from .messages import ActuatorCommand, FswInitResult, FswParams, GroundCommand, InitStatus, SensorFrame, Telemetry

REPO = Path(__file__).resolve().parents[2]
BUILD_SCRIPT = REPO / 'fsw_cpp' / 'tools' / 'build.sh'
_ID = struct.Struct('<H')


class CppUnavailable(RuntimeError):
    """No way to build or run the C++ flight software on this machine."""


def _wsl() -> str | None:
    if sys.platform != 'win32':
        return None
    return shutil.which('wsl.exe') or shutil.which('wsl')


def _posix(path: Path) -> str:
    """A path as the Linux side sees it (/mnt/c/... under WSL)."""
    path = Path(path).resolve()
    if sys.platform != 'win32':
        return str(path)
    return f'/mnt/{path.drive[0].lower()}' + path.as_posix()[2:]


def linux_argv(*args: str) -> list[str]:
    """argv that runs a Linux program: directly on Linux, through WSL on Windows."""
    if sys.platform != 'win32':
        return list(args)
    wsl = _wsl()
    if wsl is None:
        raise CppUnavailable('The C++ flight software runs under Linux; on Windows it needs WSL (wsl --install).')
    return [wsl, '-e', *args]


# Fingerprint of fsw_cpp/ at the last successful build, and the process's path.  If no
# source changed since, the build step (several seconds through WSL) is skipped.
STAMP = Path.home() / '.cache' / 'spacecraftngc' / 'fsw_cpp.stamp'
_built: dict[str, str] = {}
_build_lock = threading.Lock()


def _fingerprint() -> str:
    h = hashlib.sha256()
    for path in sorted((REPO / 'fsw_cpp').rglob('*')):
        rel = path.relative_to(REPO)
        if path.is_file() and not any(part.startswith('build') for part in rel.parts[1:-1]):
            st = path.stat()
            h.update(f'{rel.as_posix()}|{st.st_mtime_ns}|{st.st_size}\n'.encode())
    return h.hexdigest()


def build(test: bool = False, quiet: bool = True) -> str:
    """Compile the C++ flight software (incremental) and return the process's Linux path."""
    argv = linux_argv('sh', _posix(BUILD_SCRIPT), *(['--test'] if test else []))
    fingerprint = _fingerprint()
    # build.sh prints progress on stderr and the executable's path on stdout.
    r = subprocess.run(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE if quiet else None, text=True)
    if r.returncode != 0:
        detail = (r.stderr or '')[-3000:]
        raise CppUnavailable(f'Building the C++ flight software failed (exit {r.returncode}).\n{detail}')
    exe = r.stdout.strip().splitlines()[-1]
    STAMP.parent.mkdir(parents=True, exist_ok=True)
    STAMP.write_text(f'{fingerprint}\n{exe}\n', encoding='utf-8')
    return exe


def executable() -> str:
    """The process's path, rebuilt first if any file under fsw_cpp/ changed since the last build."""
    with _build_lock:                       # Monte Carlo starts runs from several threads
        if 'exe' not in _built:
            saved = STAMP.read_text(encoding='utf-8').split() if STAMP.exists() else []
            _built['exe'] = saved[1] if len(saved) == 2 and saved[0] == _fingerprint() else build()
        return _built['exe']


def forget_build():
    """After a failed start: the next run rebuilds instead of trusting the stamp."""
    with _build_lock:
        _built.clear()
        STAMP.unlink(missing_ok=True)


def _stop(proc: subprocess.Popen):
    """Close the process's input (it exits at end of input), wait for it, and close every pipe."""
    try:
        proc.stdin.close()
        proc.wait(timeout=5)
    except Exception:
        proc.kill()
        proc.wait()
    proc.stdout.close()
    proc.stderr.close()


class CppProcess:
    """FswTarget: the C++ flight software in its own process, messages framed over pipes."""

    def __init__(self, cfg):
        from .uplink import fsw_params          # here, not at import: uplink imports estimation
        params = fsw_params(cfg)                 # ValueError for anything not yet ported, before any build
        self.proc = subprocess.Popen(linux_argv(executable()), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, bufsize=0)
        self._finalizer = weakref.finalize(self, _stop, self.proc)   # stops the process if close() is never called
        try:
            self._write(params)
            status = self._read(FswInitResult).status
        except (OSError, RuntimeError) as e:
            forget_build()
            raise RuntimeError(f'{e}\nThe C++ flight software did not start; the next run rebuilds it '
                               f'(or run: python -m spacecraft_ngc.fsw.cpp build).') from e
        if status != InitStatus.OK:
            self.close()
            raise ValueError(f'The C++ flight software rejected the parameter table: {status.label}.')
        self._reply_size = 2 * _ID.size + ActuatorCommand.WIRE_SIZE + Telemetry.WIRE_SIZE

    def _write(self, *msgs):
        self.proc.stdin.write(b''.join(_ID.pack(m.MSG_ID) + m.pack() for m in msgs))

    def _read_exact(self, n: int) -> bytes:
        chunks, got = [], 0
        while got < n:
            chunk = self.proc.stdout.read(n - got)
            if not chunk:
                self.proc.wait(timeout=5)
                err = self.proc.stderr.read().decode(errors='replace').strip()
                raise RuntimeError(f'The C++ flight software stopped (exit {self.proc.returncode}). {err}')
            chunks.append(chunk)
            got += len(chunk)
        return b''.join(chunks)

    def _read(self, cls):
        data = self._read_exact(_ID.size + cls.WIRE_SIZE)
        (msg_id,) = _ID.unpack_from(data)
        if msg_id != cls.MSG_ID:
            raise RuntimeError(f'Expected {cls.__name__} (id {cls.MSG_ID}) from the C++ flight software, got id {msg_id}.')
        return cls.unpack(data[_ID.size:])

    def step(self, frame: SensorFrame, command: GroundCommand) -> tuple[ActuatorCommand, Telemetry]:
        self._write(frame, command)
        data = self._read_exact(self._reply_size)            # both replies in one read
        a_end = _ID.size + ActuatorCommand.WIRE_SIZE
        if _ID.unpack_from(data)[0] != ActuatorCommand.MSG_ID or _ID.unpack_from(data, a_end)[0] != Telemetry.MSG_ID:
            raise RuntimeError('Unexpected reply from the C++ flight software.')
        return ActuatorCommand.unpack(data[_ID.size:a_end]), Telemetry.unpack(data[a_end + _ID.size:])

    def close(self):
        self._finalizer()


def _bench(n: int = 2000):
    """Round-trip time of one step through the pipe, reference mission config."""
    import numpy as np
    from ..verification import reference_config
    cfg = reference_config()
    target = CppProcess(cfg)
    frame, command = SensorFrame(t=0.0, sim_truth_r=np.array([6.9e6, 0, 0])), GroundCommand(q_target=np.array([0, 0, 0, 1.0]))
    for _ in range(50):
        target.step(frame, command)
    t0 = time.perf_counter()
    for k in range(n):
        frame.t = float(k)
        target.step(frame, command)
    dt = (time.perf_counter() - t0) / n
    target.close()
    print(f'{n} steps: {dt * 1e6:.0f} µs per step (pipe round trip + C++ step)')


def main(argv) -> int:
    cmd = argv[0] if argv else 'build'
    try:
        if cmd == 'build':
            print(build(quiet=False))
        elif cmd == 'test':
            build(test=True, quiet=False)
        elif cmd == 'bench':
            _bench()
        else:
            print(__doc__)
            return 2
    except CppUnavailable as e:
        print(e, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
