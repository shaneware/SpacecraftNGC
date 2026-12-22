"""
The flight-software interface: generated code, wire format, and targets.

  python -m unittest tests.test_fsw_interface

The C++ check compiles fsw_cpp/tests/wire_roundtrip.cpp with g++ (native, or
inside WSL on Windows) and is skipped when no compiler is found.
"""

import shutil
import subprocess
import sys
import tempfile
import unittest
from dataclasses import fields
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from spacecraft_ngc.control.laws import BdotDetumble, PDWheels
from spacecraft_ngc.fsw import generate
from spacecraft_ngc.fsw.messages import (MAX_WHEELS, ActuatorCommand, GroundCommand, KnowledgeSource,
                                         SensorFrame, Telemetry)
from spacecraft_ngc.physics.magnetorquer import MagnetorquerAssembly, default_rods
from spacecraft_ngc.physics.reaction_wheel import ReactionWheel, WheelAssembly, default_wheels
from spacecraft_ngc.sensors import SENSOR_TYPES
from spacecraft_ngc.simulation import SimConfig, run_simulation
from spacecraft_ngc.utils.quaternions import euler_to_quat


def sample_messages():
    rng = np.random.default_rng(7)
    frame = SensorFrame(t=1234.5, imu_valid=True, imu_fresh=True, imu_omega=rng.normal(size=3),
                        imu_accel=rng.normal(size=3), mag_valid=True, mag_B=rng.normal(size=3) * 1e-5,
                        star_q=rng.normal(size=4), n_wheels=4, wheel_h=rng.normal(size=MAX_WHEELS),
                        gnss_r=rng.normal(size=3) * 7e6, sim_truth_q=rng.normal(size=4))
    return (frame, GroundCommand(q_target=np.array([0.1, -0.2, 0.3, 0.9])),
            ActuatorCommand(dipole=rng.normal(size=3), wheel_torque=rng.normal(size=3)),
            Telemetry(q_est=rng.normal(size=4), q_source=KnowledgeSource.DEAD_RECKONING,
                      omega_source=KnowledgeSource.GYRO))


def same(a, b) -> bool:
    return all(np.array_equal(getattr(a, f.name), getattr(b, f.name)) for f in fields(a))


class GeneratedCode(unittest.TestCase):
    def test_generated_files_match_the_schema(self):
        self.assertEqual(generate.main(['--check']), 0, 'run: python -m spacecraft_ngc.fsw.generate')

    def test_pack_unpack_is_exact(self):
        for msg in sample_messages():
            data = msg.pack()
            self.assertEqual(len(data), type(msg).WIRE_SIZE)
            self.assertTrue(same(type(msg).unpack(data), msg), type(msg).__name__)

    def test_every_sensor_channel_has_a_frame_field(self):
        names = {f.name for f in fields(SensorFrame)}
        for cls in SENSOR_TYPES:
            for channel in cls.channels:
                self.assertIn(f'{cls.frame_slot}_{channel}', names, cls.__name__)
            self.assertIn(f'{cls.frame_slot}_valid', names)
            self.assertIn(f'{cls.frame_slot}_fresh', names)


def _gxx_command():
    """(argv prefix that runs a shell command with g++, path translator) or None."""
    if shutil.which('g++'):
        return ['sh', '-c'], lambda p: str(p)
    wsl = shutil.which('wsl.exe') or shutil.which('wsl')
    if wsl and subprocess.run([wsl, '-e', 'sh', '-c', 'command -v g++'], capture_output=True).returncode == 0:
        def to_wsl(p):
            p = Path(p).resolve()
            return f'/mnt/{p.drive[0].lower()}' + p.as_posix()[2:]
        return [wsl, '-e', 'sh', '-c'], to_wsl
    return None


class CppWireFormat(unittest.TestCase):
    """Bytes packed by Python are read by C++ built from the generated header, and written back unchanged."""

    def test_cpp_reads_and_writes_the_same_bytes(self):
        gxx = _gxx_command()
        if gxx is None:
            self.skipTest('no g++ (native or WSL)')
        shell, path = gxx
        with tempfile.TemporaryDirectory(dir=REPO) as tmp:
            exe = Path(tmp) / 'wire_roundtrip'
            build = (f'g++ -std=c++20 -Wall -Wextra -Wpedantic -Werror -I {path(REPO / "fsw_cpp/include")} '
                     f'{path(REPO / "fsw_cpp/tests/wire_roundtrip.cpp")} -o {path(exe)}')
            b = subprocess.run(shell + [build], capture_output=True, text=True)
            self.assertEqual(b.returncode, 0, b.stderr)
            frame, command, actuators, telemetry = sample_messages()
            data = b''.join(m.pack() for m in (frame, command, actuators, telemetry))
            r = subprocess.run(shell + [path(exe)], input=data, capture_output=True)
            self.assertEqual(r.returncode, 0, r.stderr.decode())
            self.assertEqual(r.stdout, data)
            got = dict(line.split('=') for line in r.stderr.decode().split())
            self.assertEqual(float(got['t']), frame.t)
            self.assertEqual(int(got['imu_valid']), 1)
            self.assertEqual(float(got['imu_omega1']), frame.imu_omega[1])
            self.assertEqual(int(got['n_wheels']), 4)
            self.assertEqual(float(got['wheel_h5']), frame.wheel_h[5])
            self.assertEqual(float(got['q_target3']), 0.9)
            self.assertEqual(float(got['wheel_torque2']), actuators.wheel_torque[2])
            self.assertEqual(int(got['q_source']), int(KnowledgeSource.DEAD_RECKONING))


class Targets(unittest.TestCase):
    def _run(self, target, **kw):
        cfg = SimConfig(magnetorquers=MagnetorquerAssembly(default_rods()), duration_s=120.0, dt_out=5.0,
                        fsw_target=target, **kw)
        return run_simulation(cfg, rng=np.random.default_rng(3))

    def test_wire_loopback_is_bit_identical(self):
        """Packing every message to bytes changes nothing: the same run, to the last bit."""
        cases = [dict(control=BdotDetumble()),
                 dict(control=PDWheels(), wheels=WheelAssembly(default_wheels()),
                      q0=euler_to_quat(0.3, 0.2, 0.1), omega0=np.zeros(3), h_wheels0=np.array([0.01, 0, -0.01]))]
        for kw in cases:
            a, b = self._run('python', **kw), self._run('python_wire', **kw)
            for name in ('q_hist', 'omega_hist', 'm_cmd_hist', 'wheel_tau_hist', 'q_est_hist'):
                self.assertTrue(np.array_equal(getattr(a, name), getattr(b, name)), name)
            self.assertEqual(a.q_source_hist, b.q_source_hist)

    def test_too_many_wheels_is_refused(self):
        wheels = WheelAssembly([ReactionWheel.from_datasheet('Blue Canyon Technologies RWP050', 'Internal',
                                                             (1., 0., 0.))] * (MAX_WHEELS + 1))
        with self.assertRaisesRegex(ValueError, 'at most'):
            self._run('python', control=PDWheels(), wheels=wheels)


if __name__ == '__main__':
    unittest.main()
