"""
The radio link: will a packet sent now reach the ground intact?

A link budget adds gains and losses in decibels to find the signal-to-noise ratio per bit,
Eb/N0, at the ground receiver:

    C/N0  = P_tx + G_sc(θ) − L_fs − L_other + G/T − 10·log10(k)      [dB-Hz]
    Eb/N0 = C/N0 − 10·log10(R_bit)                                   [dB]

    P_tx      transmitter power, dBW
    G_sc(θ)   spacecraft antenna gain toward the station; θ is the angle off the antenna axis
    L_fs      free-space loss, 20·log10(4π·d/λ): it grows with the range d
    L_other   cable, polarization mismatch, atmosphere and ground-antenna pointing
    G/T       the ground station's antenna gain over its system noise temperature, dB/K
    k         Boltzmann's constant: 10·log10(k) = −228.6 dBW/K/Hz
    R_bit     data rate, bit/s

Two things move Eb/N0 during a pass:

  • Range.  Overhead at 500 km the station is 500 km away; at 5° elevation it is 2,100 km.
    That is 12.4 dB more free-space loss, so a pass starts and ends weakest.
  • Attitude.  The antenna is on one face of the bus.  Pointing at nadir it sees the station
    well; in a sun-safe spin the station passes behind the bus every revolution, and
    packets are lost in a pattern with the spin period.  The attitude system affects the
    communications system.

Bit errors follow from Eb/N0.  For coherent BPSK

    BER = ½·erfc(√(Eb/N0))

and a modem falls short of this ideal by its implementation loss.  A packet of n bits
arrives intact with probability (1 − BER)ⁿ.  The margin is Eb/N0 minus the Eb/N0 needed for
a BER of 1e-5 (9.6 dB plus the implementation loss).  A 60-byte packet fails 4 times in 10
million at 3 dB of margin, once in 200 at 0 dB, and one time in two at −3 dB.  Six decibels
separate a clean link from a useless one, so designers want 3 dB of margin, not 0.5.

Besides thermal noise, packets are lost to interference and short fades.  The model adds a
fixed loss fraction for those.
"""

from dataclasses import dataclass
from math import erfc, log10, pi, sqrt

import numpy as np

from ..params import param

C_M_S = 299_792_458.0
K_BOLTZMANN_DB = -228.6
BER_REQUIRED = 1e-5
EBN0_BPSK_1E5_DB = 9.59           # BPSK Eb/N0 for a BER of 1e-5


@dataclass(frozen=True)
class RadioLink:
    """A UHF telemetry downlink, as most CubeSats fly: 1 W into a body-mounted antenna, a
    tracking Yagi on the ground, 9,600 bit/s."""
    frequency_hz: float = param(437.0e6, 'Frequency (Hz)')
    tx_power_W: float = param(1.0, 'Transmit power (W)')
    antenna_gain_dbi: float = param(2.0, 'Spacecraft antenna peak gain (dBi)')
    antenna_floor_db: float = param(-15.0, 'Antenna gain behind the bus (dB from peak)')
    other_losses_db: float = param(6.0, 'Cable, polarization, atmosphere, pointing (dB)')
    ground_gt_dbk: float = param(-16.0, 'Ground station G/T (dB/K)')
    data_rate_bps: float = param(9600.0, 'Data rate (bit/s)')
    implementation_loss_db: float = param(2.0, 'Modem implementation loss (dB)')
    framing_efficiency: float = param(0.85, 'Frame efficiency (data / bits sent)')
    random_loss: float = param(0.002, 'Packets lost to interference and fades')

    @property
    def wavelength_m(self) -> float:
        return C_M_S / self.frequency_hz

    def antenna_gain_db(self, off_axis_rad: float) -> float:
        """A cardioid pattern, (1 + cos θ)/2: full gain on the axis, −3 dB at 90°, and a floor
        behind the bus where the structure blocks the signal."""
        g = 0.5 * (1.0 + np.cos(off_axis_rad))
        return self.antenna_gain_dbi + 10.0 * log10(max(g, 10.0 ** (self.antenna_floor_db / 10.0)))

    def budget(self, range_m: float, off_axis_rad: float) -> list[tuple[str, float]]:
        """The budget, term by term, in dB; the last row is Eb/N0."""
        rows = [
            ('Transmit power', 10.0 * log10(self.tx_power_W)),
            ('Spacecraft antenna', self.antenna_gain_db(off_axis_rad)),
            ('Free-space loss', -20.0 * log10(4.0 * pi * range_m / self.wavelength_m)),
            ('Other losses', -self.other_losses_db),
            ('Ground G/T', self.ground_gt_dbk),
            ('Boltzmann constant', -K_BOLTZMANN_DB),
            ('Data rate', -10.0 * log10(self.data_rate_bps)),
        ]
        return rows + [('Eb/N0', sum(v for _, v in rows))]

    def ebn0_db(self, range_m: float, off_axis_rad: float) -> float:
        return self.budget(range_m, off_axis_rad)[-1][1]

    @property
    def required_ebn0_db(self) -> float:
        """Eb/N0 for a bit error rate of 1e-5 with this modem."""
        return EBN0_BPSK_1E5_DB + self.implementation_loss_db

    def margin_db(self, range_m: float, off_axis_rad: float) -> float:
        return self.ebn0_db(range_m, off_axis_rad) - self.required_ebn0_db

    def ber(self, ebn0_db: float) -> float:
        return 0.5 * erfc(sqrt(10.0 ** ((ebn0_db - self.implementation_loss_db) / 10.0)))

    def packet_success(self, ebn0_db: float, n_bytes: int) -> float:
        """Probability a packet of n_bytes arrives with no bit error and is not lost."""
        return (1.0 - self.random_loss) * (1.0 - self.ber(ebn0_db)) ** (8 * n_bytes)

    @property
    def bytes_per_s(self) -> float:
        """Packet bytes the link carries per second."""
        return self.data_rate_bps * self.framing_efficiency / 8.0
