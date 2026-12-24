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
    kind: str              # 'imu' | 'magnetometer' | 'star_tracker' | 'sun_sensor' | 'css' | 'wheel' | 'torque_rod'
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
]}


def datasheet(product: str) -> Datasheet:
    return DATASHEETS[product]


def products_of(kind: str) -> list[str]:
    return [d.product for d in DATASHEETS.values() if d.kind == kind]
