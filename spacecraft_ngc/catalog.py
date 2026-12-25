"""
Datasheet catalog: real products whose published specifications seed the
sensor and actuator models.

Every number carries where it came from.  `verified=False` marks a value that
was NOT read from the manufacturer's datasheet (a third-party catalog, a class-
typical figure from the literature, or an installation-dependent placeholder);
the GUI shows those with a warning so users know what to replace.

A model is built from a Datasheet with `from_datasheet(...)` on the model class.
A future "drop in a PDF" importer only has to produce a Datasheet with the same
spec keys; nothing downstream changes.
"""

from dataclasses import dataclass, field


@dataclass(frozen=True)
class Spec:
    value: float
    unit: str
    source: str            # URL or citation
    note: str = ''         # variant / conditions, e.g. "x/y axes, 1σ"
    verified: bool = True  # read from the manufacturer's datasheet


@dataclass(frozen=True)
class Datasheet:
    product: str           # "Vendor Model", shown to the user
    kind: str              # 'imu' | 'magnetometer' | 'star_tracker' | 'sun_sensor' | 'css' | 'gnss' | 'wheel' | 'torque_rod' | 'imager'
    specs: dict = field(default_factory=dict)   # key -> Spec
    summary: str = ''

    def value(self, key: str) -> float:
        return self.specs[key].value

    def provenance(self) -> str:
        """Multi-line text for the GUI: every spec, its unit, source and status."""
        lines = [self.product, self.summary, '']
        for key, s in self.specs.items():
            mark = '✓' if s.verified else '⚠ unverified'
            lines.append(f"{key} = {s.value:g} {s.unit}   [{mark}] {s.note}")
            lines.append(f"    source: {s.source}")
        return '\n'.join(l for l in lines if l is not None)


ADI_ADIS16505 = 'https://www.analog.com/en/products/adis16505.html'
PNI_RM3100 = 'https://www.digimax.it/media_import/COMPONENTI/PNI/SENSORI MAGNETICI/90053/90053_DS_001.pdf'
BCT_NST_SLIDES = 'https://colorado.edu/event/ippw2018/sites/default/files/attached-files/15_-_ippw_adcs_-_dan_hegel.pdf'
STAR_TRACKER_SLEW = 'https://arxiv.org/html/2604.00542v1'
NSS_SUN = 'https://www.cubesatshop.com/wp-content/uploads/2016/06/NewSpace-Sun-Sensor_6a-1.pdf'
RWP050_CATALOG = 'https://satnow.com/products/reaction-wheels/blue-canyon-technologies/38-1186-rwp050'
ADI_ADIS16505_PDF = 'https://www.analog.com/media/en/technical-documentation/data-sheets/adis16505.pdf'
ADI_ADIS16501_PDF = 'https://www.analog.com/media/en/technical-documentation/data-sheets/adis16501.pdf'
AERO_VISTA_CAL = 'https://gi.copernicus.org/articles/12/201/2023/'
NSS_ROD = 'https://www.cubesatshop.com/wp-content/uploads/2016/06/NewSpace-Magnetorquer-Rod_7b.pdf'
CSS_CLASS = 'class-typical coarse sun sensor performance (photodiodes with cosine response); no single product'
SIMERA_MS100 = 'https://simera-sense.com/products/multiscape100/'
NOVATEL_OEM719 = 'https://docs.novatel.com/OEM7/Content/Technical_Specs_Receiver/OEM719_Performance_Specs.htm'
GNSS_LEO = ('class-typical for single-frequency receivers in LEO: ionosphere and broadcast-ephemeris errors '
            'dominate and vary over minutes; no single source')


DATASHEETS: dict[str, Datasheet] = {d.product: d for d in [
    Datasheet(
        product='Analog Devices ADIS16505-1', kind='imu',
        summary='6-axis MEMS IMU (3-axis gyro + 3-axis accelerometer) in one package.',
        specs={
            'gyro_arw_deg_rthr': Spec(0.13, '°/√hr', ADI_ADIS16505, 'angle random walk, x/y axes, 1σ'),
            'gyro_bias_instability_deg_hr': Spec(2.3, '°/hr', ADI_ADIS16505, 'in-run bias stability'),
            'gyro_range_deg_s': Spec(125.0, '°/s', ADI_ADIS16505, '-1 variant range', verified=False),
            'gyro_turn_on_bias_deg_s': Spec(0.1, '°/s', 'class-typical MEMS turn-on bias; replace from datasheet',
                                            'bias repeatability (1σ)', verified=False),
            'accel_bias_instability_ug': Spec(26.5, 'µg', ADI_ADIS16505, 'in-run bias stability, x/y'),
            'gyro_nonorthogonality_deg': Spec(0.25, '°', ADI_ADIS16505_PDF, 'axis-to-axis misalignment, ±'),
            'gyro_scale_factor_pct': Spec(0.5, '%', ADI_ADIS16501_PDF,
                                          'sensitivity error over temperature, 1σ, sibling ADIS16501',
                                          verified=False),
            'accel_vrw_mps_rthr': Spec(0.04, 'm/s/√hr', 'class-typical MEMS value; not found in sources consulted',
                                       'velocity random walk', verified=False),
        }),
    Datasheet(
        product='PNI RM3100', kind='magnetometer',
        summary='3-axis magneto-inductive magnetometer, widely flown on CubeSats.',
        specs={
            'noise_nT': Spec(15.0, 'nT', PNI_RM3100, 'at 200 cycle counts (preliminary datasheet)'),
            'hard_iron_nT': Spec(3000.0, 'nT', AERO_VISTA_CAL,
                                 'installation dependent; the AERO/VISTA HMC1053 unit read 4300 nT RMS before calibration',
                                 verified=False),
            'soft_iron_pct': Spec(2.0, '%', AERO_VISTA_CAL, 'installation dependent placeholder', verified=False),
            'max_rate_hz': Spec(430.0, 'Hz', PNI_RM3100, 'single-axis, low cycle count'),
        }),
    Datasheet(
        product='Blue Canyon Technologies NST', kind='star_tracker',
        summary='Nano star tracker; full attitude when stars are visible and the Sun/Earth are out of view.',
        specs={
            'cross_boresight_arcsec': Spec(3.0, 'arcsec', BCT_NST_SLIDES, 'boresight accuracy, 1σ (2018 slides)'),
            'roll_arcsec': Spec(20.0, 'arcsec', BCT_NST_SLIDES, 'roll-axis accuracy, 1σ (2018 slides)'),
            'update_rate_hz': Spec(5.0, 'Hz', BCT_NST_SLIDES, 'attitude solution rate'),
            'sun_exclusion_deg': Spec(45.0, '°', BCT_NST_SLIDES, 'half-cone sun keep-out, standard baffle'),
            'earth_exclusion_deg': Spec(25.0, '°', 'placeholder; not found in sources consulted',
                                        'keep-out from Earth limb', verified=False),
            'max_rate_deg_s': Spec(1.0, '°/s', STAR_TRACKER_SLEW, 'class-typical 1–3 °/s', verified=False),
        }),
    Datasheet(
        product='NewSpace Systems NFSS-411', kind='sun_sensor',
        summary='Digital fine sun sensor on one face; blind in eclipse and outside its field of view.',
        specs={
            'accuracy_deg': Spec(0.1, '° RMS', NSS_SUN, 'over field of view'),
            'fov_deg': Spec(140.0, '° full cone', NSS_SUN, 'column assignment ambiguous in sheet', verified=False),
            'update_rate_hz': Spec(5.0, 'Hz', NSS_SUN, 'typical'),
        }),
    Datasheet(
        product='Generic coarse sun sensors (one per face)', kind='css',
        summary='Six photodiodes, one per face, with cosine response: the Sun direction from any attitude, '
                'to a few degrees.  Earth albedo, which adds error on real units, is not modeled.',
        specs={
            'accuracy_deg': Spec(3.0, '° 1σ', CSS_CLASS, 'without albedo; real units 1–5°', verified=False),
            'update_rate_hz': Spec(10.0, 'Hz', CSS_CLASS, 'analog, sampled by the flight computer',
                                   verified=False),
        }),
    Datasheet(
        product='Blue Canyon Technologies RWP050', kind='wheel',
        summary='CubeSat reaction wheel.',
        specs={
            'h_max_Nms': Spec(0.050, 'N·m·s', RWP050_CATALOG, 'momentum capacity (third-party catalog)',
                              verified=False),
            'tau_max_Nm': Spec(0.007, 'N·m', RWP050_CATALOG, 'max torque (third-party catalog)',
                               verified=False),
        }),
    Datasheet(
        product='NewSpace Systems NCTR-M002', kind='torque_rod',
        summary='Magnetorquer rod.',
        specs={
            'm_max_Am2': Spec(0.2, 'A·m²', NSS_ROD, 'magnetic moment; linearity <±5%'),
        }),
    Datasheet(
        product='Simera Sense MultiScape100', kind='imager',
        summary=('Multispectral push-broom imager for 6U CubeSats: one CMOS line sensor behind a 95 mm '
                 'telescope, 1 panchromatic + 7 VNIR bands, digital TDI.  4.75 m GSD and 19.4 km swath '
                 'at 500 km.'),
        specs={
            'focal_length_mm': Spec(580.0, 'mm', SIMERA_MS100, 'effective focal length'),
            'aperture_mm': Spec(95.0, 'mm', SIMERA_MS100, 'entrance aperture'),
            'pixel_um': Spec(5.5, 'µm', SIMERA_MS100, 'pixel size'),
            'pixels_across': Spec(4096, 'pixels', SIMERA_MS100, 'across-track resolution'),
            'fov_deg': Spec(2.22, '°', SIMERA_MS100, 'full field of view, across track'),
            'gsd_500km_m': Spec(4.75, 'm', SIMERA_MS100, 'ground sample distance at 500 km, nadir'),
            'swath_500km_km': Spec(19.4, 'km', SIMERA_MS100, 'swath at 500 km'),
            'tdi_max': Spec(32, 'stages', SIMERA_MS100, 'digital TDI, 1–32 stages set per band'),
            'bands': Spec(8, 'bands', SIMERA_MS100, '1 panchromatic + 7 VNIR, 450–900 nm'),
            'bit_depth': Spec(12, 'bit', SIMERA_MS100, 'pixel depth'),
            'power_imaging_W': Spec(7.0, 'W', SIMERA_MS100, 'imaging mode, 1,400 mA at 5 V'),
            'power_idle_W': Spec(3.25, 'W', SIMERA_MS100, 'idle mode, 650 mA at 5 V'),
            'mass_kg': Spec(1.26, 'kg', SIMERA_MS100, '±5%'),
        }),
    Datasheet(
        product='NovAtel OEM719 (space-licensed firmware)', kind='gnss',
        summary='Multi-frequency GNSS receiver card flown on CubeSats.  The commercial firmware stops above '
                '600 m/s (export licensing); in orbit (7.6 km/s) a space-licensed firmware is needed.',
        specs={
            'position_rms_m': Spec(1.5, 'm RMS', NOVATEL_OEM719, 'single point L1, ideal open sky'),
            'velocity_rms_mps': Spec(0.03, 'm/s RMS', NOVATEL_OEM719, 'upper bound (<0.03)'),
            'time_rms_ns': Spec(5.0, 'ns RMS', NOVATEL_OEM719, 'upper bound (<5 ns), RF and antenna delay excluded'),
            'ttff_cold_s': Spec(34.0, 's', NOVATEL_OEM719, 'upper bound; no almanac, ephemeris, position or time'),
            'ttff_hot_s': Spec(20.0, 's', NOVATEL_OEM719, 'upper bound; almanac, recent ephemeris, position, time'),
            'reacquisition_s': Spec(0.5, 's', NOVATEL_OEM719, 'L1, typical'),
            'max_rate_hz': Spec(100.0, 'Hz', NOVATEL_OEM719, 'position output'),
            'error_correlation_s': Spec(600.0, 's', GNSS_LEO, 'time constant of the slowly varying error',
                                        verified=False),
            'latency_s': Spec(0.1, 's', GNSS_LEO, 'fix epoch to message arrival', verified=False),
        }),
]}


def datasheet(product: str) -> Datasheet:
    return DATASHEETS[product]


def products_of(kind: str) -> list[str]:
    return [d.product for d in DATASHEETS.values() if d.kind == kind]
