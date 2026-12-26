"""
Housekeeping: which values the spacecraft sends home, how often, and at what resolution.

The flight software knows hundreds of values every step; the radio carries about a kilobyte a
second.  So telemetry is a design: a list of packets, each a fixed list of fields, each field
quantized to the resolution the ground needs.

A field is sent either as a float32 or as an integer count of a chosen least significant bit
(LSB).  The engineering value is counts × LSB, so the LSB is the resolution, and the integer's
range sets the largest value:

    wheel momentum, int16, LSB 0.002 mN·m·s:  range ±65.5 mN·m·s (capacity 50), resolution 0.002
    magnetic field, int16, LSB 2 nT:          range ±65.5 µT (field at 500 km ≤ 50 µT)

How to choose the LSB: well below the smallest change anyone will trend, and the range above
the largest value the unit can report.  Attitude is the counter-example: a quaternion
component as int16 would have an LSB of 1/32767, an angle resolution of 2/32767 rad = 0.0035°,
half the relative pointing requirement (ADCS-004, 0.01°).  Trending pointing stability would
then show the quantization, not the spacecraft, so attitude goes as float32.

One integer code per type is reserved for "no value" (a sensor reading marked invalid): the
most negative count for signed fields, the largest for unsigned.  Never zero: zero is a value.

A value beyond the range is sent as the largest count: it saturates.  The ground sees a flat top
and must know that the true value may be larger.

Each packet is defined once and has two APIDs: real time (sent while a station is in view, every
second) and recorded (stored on board every few seconds, played back later).  Separate APIDs
keep separate sequence counts, so the ground can find gaps in each stream.
"""

import struct
from dataclasses import dataclass
from functools import cached_property, reduce

import numpy as np

from ..fsw.messages import UNITS

STORED_BIT = 0x400          # APID of the recorded copy = the real-time APID with bit 10 set

_SIGNED_MISSING = {'b': -128, 'h': -32768, 'i': -(1 << 31)}
_UNSIGNED_MISSING = {'B': 255, 'H': 65535, 'I': (1 << 32) - 1}


@dataclass(frozen=True)
class Field:
    name: str
    unit: str            # engineering unit, as the ground displays it
    code: str            # struct code: f float32; b h i signed 8/16/32 bit; B H I unsigned
    source: str          # dotted attribute path on the on-board snapshot (cdh.Onboard)
    n: int = 1           # values in the field (e.g. 4 for a quaternion)
    scale: float = 1.0   # engineering value = source value × scale (e.g. rad → deg)
    lsb: float = 1.0     # engineering units per count (integer codes only)
    desc: str = ''

    @property
    def missing(self):
        return _SIGNED_MISSING.get(self.code, _UNSIGNED_MISSING.get(self.code))

    @property
    def range(self) -> tuple[float, float]:
        """(lowest, highest) engineering value the field can carry."""
        if self.code == 'f':
            return -3.4e38, 3.4e38
        if self.code in _SIGNED_MISSING:
            hi = -_SIGNED_MISSING[self.code] - 1
            return -hi * self.lsb, hi * self.lsb
        return 0.0, (_UNSIGNED_MISSING[self.code] - 1) * self.lsb

    def counts(self, value) -> list:
        v = np.atleast_1d(np.asarray(value, float)) * self.scale
        if v.size != self.n:
            raise ValueError(f'{self.name}: {v.size} values for a field of {self.n}')
        if self.code == 'f':
            return list(v)
        lo, hi = self.range
        c = np.round(np.clip(v, lo, hi) / self.lsb)
        return [self.missing if np.isnan(x) else int(x) for x in c]

    def value(self, counts) -> np.ndarray:
        c = np.asarray(counts, float)
        if self.code == 'f':
            return c
        return np.where(c == self.missing, np.nan, c * self.lsb)


def _resolve(obj, path: str):
    return reduce(getattr, path.split('.'), obj)


@dataclass(frozen=True)
class PacketDef:
    apid: int
    name: str
    title: str
    fields: tuple

    @cached_property
    def struct(self) -> struct.Struct:
        return struct.Struct('>' + ''.join(f.code * f.n for f in self.fields))

    def __getstate__(self):
        # A struct.Struct cannot be pickled; drop the cached one so a result can cross to
        # another process (the GUI's run worker).  It is rebuilt on first use.
        state = self.__dict__.copy()
        state.pop('struct', None)
        return state

    @property
    def size(self) -> int:
        """Bytes of data (the packet adds ccsds.OVERHEAD_BYTES)."""
        return self.struct.size

    def field(self, name: str) -> Field:
        return next(f for f in self.fields if f.name == name)

    def pack(self, snapshot) -> bytes:
        out = []
        for f in self.fields:
            out += f.counts(_resolve(snapshot, f.source))
        return self.struct.pack(*out)

    def unpack(self, data: bytes) -> dict:
        """field name -> engineering value: a float for one-value fields, else an array."""
        flat, out, k = self.struct.unpack(data), {}, 0
        for f in self.fields:
            v = f.value(flat[k:k + f.n])
            out[f.name] = float(v[0]) if f.n == 1 else v
            k += f.n
        return out


F = Field
DEG, NT, MILLI = float(np.degrees(1.0)), 1e9, 1e3


def packet_set(n_wheels: int, n_rods: int) -> tuple:
    """The housekeeping packets of a spacecraft with these actuators."""
    actuators = tuple(f for f in (
        F('wheel_h', 'mN·m·s', 'h', 'wheel_h', n_wheels, MILLI, 0.002, desc='wheel momentum (tachometer)'),
        F('wheel_torque_cmd', 'mN·m', 'h', 'wheel_torque_cmd', n_wheels, MILLI, 0.0002,
          desc='motor torque commanded on each wheel'),
        F('wheel_drag', 'µN·m', 'h', 'wheel_drag', n_wheels, 1e6, 0.01,
          desc='filtered torque each wheel fails to deliver against its spin (bearing drag)'),
        F('rod_cmd', 'A·m²', 'h', 'rod_cmd', n_rods, 1.0, 1e-5, desc='dipole commanded along each rod'),
        F('rod_meas', 'A·m²', 'h', 'rod_meas', n_rods, 1.0, 1e-5, desc="dipole from each rod's current sense"),
    ) if f.n)
    return tuple(p for p in (
        PacketDef(0x10, 'ADCS_STATUS', 'ADCS status', (
            F('system_mode', '', 'B', 'tlm.system_mode', desc='SystemMode'),
            F('adcs_mode', '', 'B', 'tlm.adcs_mode', desc='AdcsMode'),
            F('q_source', '', 'B', 'tlm.q_source', desc='KnowledgeSource of the attitude'),
            F('omega_source', '', 'B', 'tlm.omega_source', desc='KnowledgeSource of the rate'),
            F('unit_failed', '', 'I', 'unit_failed_mask', desc=f'bit u set: Unit u isolated by FDIR ({UNITS} units)'),
            F('power_off', '', 'I', 'power_off_mask', desc='bit u set: power switch of Unit u opened by FDIR'),
            F('payload_on', '', 'B', 'tlm.payload_on'),
            F('cmd_last_seq', '', 'B', 'tlm.cmd_last_seq', desc='sequence number of the last command handled'),
            F('cmd_last_status', '', 'B', 'tlm.cmd_last_status', desc='CommandStatus'),
            F('queue_depth', '', 'B', 'tlm.queue_depth', desc='time-tagged commands waiting on board'),
            F('pointing_error', 'deg', 'H', 'tlm.pointing_error', scale=DEG, lsb=0.003,
              desc='estimated attitude to the guidance reference'),
            F('star_sun_margin', 'deg', 'h', 'tlm.star_sun_margin', scale=DEG, lsb=0.01),
            F('star_earth_margin', 'deg', 'h', 'tlm.star_earth_margin', scale=DEG, lsb=0.01),
        )),
        PacketDef(0x11, 'ADCS_ATTITUDE', 'Attitude and rate', (
            F('q_est', '', 'f', 'tlm.q_est', 4, desc='estimated attitude, body to ECI, [x y z w]'),
            F('omega_est', 'deg/s', 'f', 'tlm.omega_est', 3, DEG, desc='estimated body rate'),
            F('q_ref', '', 'f', 'tlm.q_ref', 4, desc='guidance reference attitude'),
        )),
        PacketDef(0x12, 'ADCS_ESTIMATOR', 'Estimator and controller', (
            F('bias_est', 'deg/h', 'f', 'tlm.bias_est', 3, DEG * 3600.0, desc='estimated gyro bias'),
            F('sigma_att', 'deg', 'f', 'sigma_att', 3, DEG, desc='1σ attitude uncertainty (MEKF covariance)'),
            F('sigma_bias', 'deg/h', 'f', 'sigma_bias', 3, DEG * 3600.0, desc='1σ gyro-bias uncertainty'),
            F('nis', '', 'f', 'tlm.nis', desc='normalized innovation squared this step'),
            F('nis_dof', '', 'B', 'tlm.nis_dof'),
            F('tau_int', 'mN·m', 'f', 'tlm.tau_int', 3, MILLI, desc='PID integral torque'),
            F('tau_ff', 'mN·m', 'f', 'tlm.tau_ff', 3, MILLI, desc='disturbance feedforward torque'),
        )),
        PacketDef(0x13, 'ADCS_SENSORS', 'Sensor readings', (
            F('valid', '', 'B', 'valid_mask', desc='bits: 0 IMU, 1 magnetometer, 2 sun sensor, 3 star tracker, 4 CSS'),
            F('gyro', 'deg/s', 'f', 'frame.imu_omega', 3, DEG, desc='raw (uncalibrated) gyro rate'),
            F('mag', 'nT', 'h', 'mag_B', 3, NT, 2.0, desc='raw magnetometer field'),
            F('sun', '', 'h', 'sun_s', 3, 1.0, 1.0 / 32767.0, desc='fine sun sensor unit vector, body'),
            F('star_q', '', 'f', 'star_q', 4, desc='star-tracker attitude, body to ECI'),
        )),
        PacketDef(0x14, 'ADCS_ACTUATORS', 'Wheels and torque rods', actuators),
        PacketDef(0x15, 'NAV', 'Navigation and time', (
            F('nav_source', '', 'B', 'tlm.nav_source', desc='KnowledgeSource of the orbit (NAV_GNSS, NAV_PROPAGATED…)'),
            F('sats', '', 'B', 'frame.gnss_sats', desc='satellites in the last fix (0: no fix)'),
            F('pdop', '', 'H', 'gnss_pdop', lsb=0.01, desc='position dilution of precision of the last fix'),
            F('fix_age', 's', 'H', 'tlm.nav_fix_age', lsb=1.0, desc='time since navigation last used a fix'),
            F('rejected', '', 'B', 'tlm.nav_rejected', desc='fixes rejected in a row by the innovation gate'),
            F('sigma_r', 'm', 'H', 'nav_sigma_r3', lsb=0.1, desc='3σ position uncertainty the filter reports'),
            F('r_est', 'km', 'f', 'tlm.r_est', 3, 1e-3, desc='onboard position, ECI (float32: 0.5 m steps)'),
            F('time_state', '', 'B', 'time_state', desc='time service: 0 free running, 1 locked, 2 holdover'),
            F('pps_offset', 'ns', 'f', 'pps_offset', scale=1e9, desc='clock minus the last GNSS pulse, as measured'),
        )),
        PacketDef(0x20, 'EPS', 'Power', (
            F('soc', '', 'H', 'soc', lsb=1.0 / 65534.0, desc='battery state of charge'),
            F('array_W', 'W', 'H', 'p_in', lsb=0.01, desc='solar array power'),
            F('load_W', 'W', 'H', 'load', lsb=0.01, desc='total load'),
            F('tx_on', '', 'B', 'transmitting', desc='transmitter switched on (1)'),
            F('wheels_on', '', 'B', 'wheel_switch_mask', desc='bit i set: wheel i+1 switched on'),
        )),
        PacketDef(0x30, 'CDH', 'Data handling', (
            F('recorder_kib', 'KiB', 'H', 'recorder_used', scale=1 / 1024.0, lsb=0.1,
              desc='recorder in use'),
            F('overwritten', '', 'H', 'overwritten', desc='recorded packets overwritten before playback (wraps)'),
            F('events', '', 'H', 'event_count', desc='events raised so far (wraps)'),
        )),
    ) if p.fields)


EVENTS = PacketDef(0x40, 'EVENTS', 'Flight-software event', (
    F('counter', '', 'H', 'counter', desc='event number since boot: the ground removes duplicates with it'),
    F('kind', '', 'B', 'kind', desc='FswEvent'),
    F('arg', '', 'i', 'arg'),
    F('detail', '', 'i', 'detail'),
))
