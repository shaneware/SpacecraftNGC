"""
The guided tours: three operational stories that walk through every feature of the app.

A tour is data.  Each step names what to spotlight (a CSS selector on the real page), what to
open first so the target is on screen (`enter`), what "Do it for me" does (`do`), and the
condition that completes the step when the user does it themselves (`wait`).  The web layer
interprets the action and condition tuples; a test checks that every target exists, every
scenario and recipe resolves, and every lesson link points at a real topic.

Actions                              Conditions
  ('scenario', name)                   ('scenario', name)       the workspace has it loaded
  ('panel', key | '')                  ('panel', key)           that rail panel is open
  ('page', key)                        ('page', key)            that chart page is showing
  ('run', recipe key)                  ('result', recipe key)   that recipe's result is loaded
  ('seek', minutes)                    ('seeked',)              the user moved the timeline
  ('play',)                            ('learn',)               the learn drawer is open
  ('learn', topic, section)            ('graded',)              the drill has been graded
  ('close_learn',)
  ('telemetry', parameter)
  ('trend', parameter, fit)
  ('drill_answer',)                    fills in the true diagnosis
  ('drill_submit',)

Text may hold {fact} placeholders, filled from the tour's `facts(results)` once a run is in.
"""

from __future__ import annotations

import re
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from .recordings import Recipe


def T(name: str) -> str:
    """The selector of an element marked data-tour=name."""
    return f'[data-tour="{name}"]'


def L(key: str) -> str:
    """The selector of an element marked data-learn=key.  Chart keys point at the chart card, not at
    a status chip that shares the key."""
    return (f'#charts-root [data-learn="{key}"]' if key.startswith('chart.') else f'[data-learn="{key}"]')


@dataclass(frozen=True)
class Step:
    title: str
    body: str
    target: str = ''
    chapter: str = ''
    enter: tuple = ()
    do: tuple = ()
    do_label: str = ''
    wait: tuple | None = None
    demonstrates: str = ''


@dataclass(frozen=True)
class Tour:
    key: str
    title: str
    tagline: str
    role: str
    minutes: int
    shows: tuple                      # what a reviewer will see, for the home card
    recipes: dict
    steps: tuple
    facts: Callable = field(default=lambda results: {})

    def text(self, s: str, results: dict) -> str:
        """`s` with its {fact} placeholders filled ("…" until the run that knows it is in)."""
        try:
            facts = self.facts(results)
        except Exception:
            facts = {}
        return s.format_map(defaultdict(lambda: '…', facts))


def _deg_s(x) -> float:
    return float(np.degrees(x))


# ===================================================================================== B-dot
BDOT = 'Post-deployment tumble (B-dot)'
ADCS001_RAD_S = float(np.radians(0.5))     # "detumbled": below 0.5 °/s, ADCS-001's own threshold


def _bdot_facts(results):
    out = {}
    run = results.get('bdot_run')
    if run is not None:
        r = run.nominal
        w = np.degrees(np.linalg.norm(r.omega_hist, axis=1))
        out['rate0'] = f'{w[0]:.1f}'
        below = np.flatnonzero(w < 0.5)
        out['below_min'] = f'{r.t[below[0]] / 60:.0f}' if len(below) else 'never'
        out['below_txt'] = f'after {r.t[below[0]] / 60:.0f} min' if len(below) else 'not within the run'
        out['rate_end'] = f'{w[-1]:.2f}'
        out['settle_min'] = f'{r.settling_time_s / 60:.0f}' if r.settling_time_s else 'not within the run'
        out['power_pct'] = f'{100 * float(np.mean(r.power_hist)):.0f}'
        out['eclipse_pct'] = f'{100 * float(np.mean(r.eclipse_hist)):.0f}'
        tau = np.linalg.norm(r.tau_hist, axis=1)
        out['torque_uNm'] = f'{1e6 * float(np.percentile(tau, 95)):.1f}'
    mc = results.get('bdot_mc')
    if mc is not None:
        m = re.search(r'(\d+)% converged', mc.summary or '')
        out['mc_pct'] = m.group(1) if m else '…'
        band = mc.bands.get('omega')
        if band is not None:
            hi = np.degrees(band.hi)                  # 95th percentile of |ω| across the runs, per sample
            ok = np.flatnonzero(hi < 0.5)
            out['mc_p95_min'] = f'{band.t[ok[0]] / 60:.0f}' if len(ok) else 'not within the run'
            out['mc_p95_txt'] = f'by {band.t[ok[0]] / 60:.0f} min' if len(ok) else 'not within the run'
            out['mc_end'] = f'{hi[-1]:.2f}'
    return out


BDOT_TOUR = Tour(
    key='detumble',
    title='Detumble after separation',
    tagline='The first hours of a mission: stop a tumbling spacecraft with nothing but magnets.',
    role='ADCS engineer, launch and early operations',
    minutes=8,
    shows=('Spacecraft configuration and the 3D view', 'B-dot control and its physics',
           'Linked charts and timeline playback', 'Hover-to-learn and the lessons', 'Monte Carlo dispersion'),
    recipes={
        'bdot_run': Recipe('bdot_run', BDOT, label='B-dot detumble, 3 h'),
        'bdot_mc': Recipe('bdot_mc', BDOT, 'MonteCarlo',
                          edits=(('fidelity', 'Quick'), ('duration_s', 17100.0),
                                 ('laws.bdot.settle_threshold', ADCS001_RAD_S),
                                 ('analyses.MonteCarlo.n_runs', 20), ('analyses.MonteCarlo.max_workers', 4)),
                          label='Monte Carlo, 20 launches over three orbits'),
    },
    facts=_bdot_facts,
    steps=(
        Step('RefSat-6 has just left the deployer',
             '<p>RefSat-6 is a 6U CubeSat for Earth imaging.  The deployer spring has pushed it into a '
             '500 km sun-synchronous orbit, tumbling at several degrees per second.  Nobody on the ground '
             'can talk to it yet.</p><p>Your job: configure the attitude control system so the spacecraft '
             '<b>stops its own tumble</b>, then prove it works across the uncertainty a real launch brings.</p>'
             '<p class="muted">Everything here is the real app.  Use <b>Next</b>, or do each step yourself; '
             '<b>Esc</b> leaves the tour.</p>',
             chapter='Tour 1 · Detumble'),
        Step('Load the scenario',
             'A scenario sets every input for one situation in one click: the bus, sensors, actuators, '
             'control law, orbit and run length.  Choose <b>Post-deployment tumble (B-dot)</b>.',
             target=T('scenario'), chapter='Configure', do=(('scenario', BDOT),), do_label='Load it for me',
             wait=('scenario', BDOT)),
        Step('The spacecraft, as configured',
             'This is the configured bus.  Red, green and blue are the body x, y and z axes.  The '
             'bars on the faces are the <b>magnetorquer rods</b>.  Drag to orbit the view and scroll to '
             'zoom.  Clicking a face in the Actuators panel places a new rod there.',
             target=T('scene'), chapter='Configure'),
        Step('Three magnetorquer rods',
             '<p>A rod is an electromagnet.  Its dipole <b>m</b> in the Earth\'s field <b>B</b> makes a '
             'torque <b>m × B</b>.</p><p>That cross product is the catch.  No torque is possible along '
             '<b>B</b>, so at any instant three rods control only two axes.  The field turns as the '
             'spacecraft orbits, which is why rods work at all.</p>',
             target=T('panel'), chapter='Configure', enter=(('panel', 'actuators'),)),
        Step('The control law: B-dot',
             '<p>B-dot commands <b>m = −k·dB/dt</b>.  When the body spins, the field seen in body axes '
             'turns, and opposing that change removes rotational energy.  It needs only a '
             'magnetometer, so it works before any attitude is known.</p><p><b>Try hover-to-learn:</b> '
             'rest the pointer on any field here for a moment and a short explanation appears, with a '
             'link to the full lesson.</p>',
             target=T('control.law'), chapter='Configure', enter=(('panel', 'control'),)),
        Step('Fly it',
             'Press <b>Run</b>.  The simulation runs in its own process, so the page stays live, and the '
             'progress bar shows the time left.  In the tour this replays a recorded run of the same '
             'configuration; <b>Run it live</b> on the result banner flies it again.',
             target=T('run'), chapter='Fly', enter=(('panel', ''),), do=(('run', 'bdot_run'),),
             do_label='Run it for me', wait=('result', 'bdot_run')),
        Step('The tumble dies away',
             '<p>The spin started at <b>{rate0} °/s</b> and dropped below 0.5 °/s at '
             '<b>{below_min} min</b>.  It ended at {rate_end} °/s.</p><p>It does not reach zero.  B-dot '
             'damps the rate relative to the <i>field</i>, which turns twice per orbit, so the body '
             'settles near twice the orbit rate.  That is correct behaviour, not an error.</p>',
             target=L('chart.body_rates'), chapter='Read the result', enter=(('page', 'attitude'),),
             demonstrates='ADCS-001: the rate falls below 0.5 °/s within 3 orbits using only the '
                          'magnetometer and rods, verified in the full nonlinear simulation.'),
        Step('Every chart shares one timeline',
             'Drag the timeline, or click any point on a chart, and every chart cursor and the 3D '
             'spacecraft move to that moment.  Hover one chart and a crosshair appears on all of '
             'them.  <b>Space</b> plays the run and the arrow keys step through it.',
             target=T('timeline'), chapter='Read the result', do=(('seek', 30), ('play',)),
             do_label='Play from 30 min', wait=('seeked',)),
        Step('How little torque that took',
             'The rods made at most about <b>{torque_uNm} µN·m</b>, about the weight of a grain of sand on '
             'a 10 cm lever.  Small torques, applied patiently over a whole orbit, are how a magnetic '
             'ADCS works.',
             target=L('chart.control_torque'), chapter='Read the result'),
        Step('Power while tumbling',
             'The arrays gave <b>{power_pct}%</b> of their full-Sun output on average, and the shaded '
             'spans are eclipse ({eclipse_pct}% of the time).  A tumbling spacecraft averages the cosine '
             'of the Sun angle over every attitude, so detumbling quickly is also a power problem.',
             target=L('chart.solar_power'), chapter='Read the result'),
        Step('The lesson behind it',
             'Every item explains itself on hover, and <b>Learn more</b> opens the full lesson here, '
             'beside the work: the derivation, a worked example, and a quiz that checks you '
             'understood.  This is the B-dot lesson.',
             target=T('learn-drawer'), chapter='Learn', do=(('learn', 'bdot_control', 'Algorithm'),),
             do_label='Open the lesson', wait=('learn',)),
        Step('One run proves little: run twenty',
             'A real tip-off is uncertain.  The Monte Carlo varies the initial attitude and rate, sensor '
             'noise and hardware errors, and flies each case for three orbits, the window ADCS-001 allows.  '
             'The shaded bands on every chart show the spread.',
             target=T('analysis-menu'), chapter='Prove it', enter=(('close_learn',),),
             do=(('run', 'bdot_mc'),), do_label='Run the Monte Carlo', wait=('result', 'bdot_mc')),
        Step('The spread across twenty launches',
             '<p><b>{mc_pct}%</b> of the twenty launches got below 0.5 °/s within three orbits.  By '
             '<b>{mc_p95_min} min</b> the slowest 5% were there too, and at the end the 95th-percentile rate '
             'was {mc_end} °/s.</p><p>The band is the 5–95% envelope of the runs and the line is the nominal '
             'case.  If one run fails, the band shows it.</p>',
             target=L('chart.body_rates'), chapter='Prove it', enter=(('page', 'attitude'),),
             demonstrates='Verification by analysis: a requirement checked across dispersed initial '
                          'conditions and hardware, not one lucky run.'),
        Step('What this tour demonstrated',
             '<ul><li><b>Physics.</b> Magnetic torque m × B, why rods are underactuated, and the B-dot '
             'law that works with no attitude knowledge.</li><li><b>Engineering.</b> A requirement '
             '(ADCS-001) verified in a nonlinear simulation, then across a Monte Carlo campaign.</li>'
             '<li><b>Tools.</b> Scenarios, the 3D configuration view, linked charts, timeline '
             'playback, hover-to-learn and the lessons.</li></ul>'
             '<p>Your numbers: |ω| fell below 0.5 °/s <b>{below_txt}</b>.  Across twenty launches, '
             '<b>{mc_pct}%</b> met ADCS-001, and 95% of them were below 0.5 °/s <b>{mc_p95_txt}</b>.</p>'
             '<p>Next: <b>Fly an imaging pass</b> covers fine pointing, the pointing budget and loop '
             'margins.  <b>A wheel seizes</b> covers fault protection and operations.</p>',
             chapter='Tour 1 · Complete'),
    ),
)


# =============================================================================== Imaging pass
IMAGING = 'RefSat-6 mission: one imaging pass'
STRIP = 'RefSat-6: imaging strip and pointing budget (MIS-001..003)'
HOLD = 'RefSat-6: PID pointing hold (ADCS-002)'


def _imaging_facts(results):
    out = {}
    run = results.get('img_run')
    if run is not None:
        r = run.nominal
        on = r.payload_on_hist.astype(bool) if len(r.payload_on_hist) else np.zeros(0, bool)
        out['image_s'] = f'{on.sum() * (r.t[1] - r.t[0]):.0f}' if on.any() else '0'
        if on.any():
            out['image_start'] = f'{r.t[np.flatnonzero(on)[0]] / 60:.0f}'
            out['point_err'] = f'{np.nanpercentile(np.abs(r.angle_error_hist[on]), 99.73):.3f}'
            out['know_err'] = f'{np.nanpercentile(r.knowledge_error_deg[on], 99.73):.4f}'
    b = results.get('img_budget')
    if b is not None and b.budget is not None:
        bb = b.budget
        out['ape'] = f'{bb.ape_3s_deg:.4f}'
        out['geo'] = f'{bb.geolocation_3s_m:.0f}'
    lin = results.get('img_linear')
    if lin is not None and lin.linear is not None:
        ax = lin.linear.axes
        out['pm'] = f'{min(a.pm_deg for a in ax):.0f}'
        out['gm'] = f'{min(min(a.gm_upper_db, abs(a.gm_lower_db)) for a in ax):.1f}'
    return out


IMAGING_TOUR = Tour(
    key='imaging',
    title='Fly an imaging pass',
    tagline='From mode logic to a geolocated image: fine pointing, its error budget and its margins.',
    role='GNC engineer, payload operations',
    minutes=9,
    shows=('Mission phases and the mode manager', 'Target-tracking guidance with reaction wheels',
           'MEKF attitude knowledge and its honesty check', 'Pointing and geolocation budget (ECSS terms)',
           'Frequency-domain margins checked against the simulation', 'The C++ flight software'),
    recipes={
        'img_run': Recipe('img_run', IMAGING, label='One imaging pass, flown by the mode manager'),
        'img_budget': Recipe('img_budget', STRIP, 'PointingBudgetAnalysis', label='Pointing budget'),
        'img_linear': Recipe('img_linear', HOLD, 'LinearAnalysis', label='Linear analysis'),
    },
    facts=_imaging_facts,
    steps=(
        Step('A target is coming up',
             '<p>RefSat-6 is commissioned and in nominal operations.  The planner has a target on the next '
             'orbit.  For the image to be useful, the imager must point to a tenth of a degree, hold '
             'steady while the strip is swept, and the pixels must be placed on the ground to within '
             '150 m.</p><p>This tour follows one pass from the mode logic to the error budget.</p>',
             chapter='Tour 2 · Imaging'),
        Step('Load the imaging pass',
             'This scenario uses the RefSat-6 flight layout: imager on −Z, star tracker canted away from '
             'the Earth, three reaction wheels.  The flight software\'s mode manager flies phase 5, '
             'nominal imaging.',
             target=T('scenario'), chapter='Configure', do=(('scenario', IMAGING),), do_label='Load it for me',
             wait=('scenario', IMAGING)),
        Step('Mission operations are on',
             'With mission phases on, no single control law is chosen.  The flight software\'s mode '
             'manager picks one for each mode (sun-safe, nadir, target tracking), and a ground team '
             'commands it during station passes.  The planner schedules imaging windows over the '
             'targets listed here.',
             target=T('panel'), chapter='Configure', enter=(('panel', 'mission'),)),
        Step('Fly the pass',
             'Run it.  This replays the recorded pass; <b>Run it live</b> flies it again.',
             target=T('run'), chapter='Fly', enter=(('panel', ''),), do=(('run', 'img_run'),),
             do_label='Run it for me', wait=('result', 'img_run')),
        Step('What the flight software decided',
             'The mode timeline shows the system mode (it bounds what the ADCS may do) and the ADCS mode '
             'beneath it.  Imaging started at <b>{image_start} min</b> and lasted <b>{image_s} s</b>.  '
             'Guidance slews to the target, then tracks it as the ground moves under the orbit.',
             target=L('chart.modes'), chapter='Read the result', enter=(('page', 'modes'),)),
        Step('Pointing while imaging',
             'While the imager was on, the pointing error stayed below <b>{point_err}°</b> (3σ).  '
             'ADCS-002 requires 0.1°.  The PID law with reaction wheels does the work, and the rods '
             'dump wheel momentum in the background.',
             target=L('chart.attitude_error'), chapter='Read the result', enter=(('page', 'attitude'),),
             demonstrates='ADCS-002 pointing in the closed loop, with guidance, real sensor models and '
                          'disturbances.'),
        Step('Knowing where you point',
             '<p>Control can only be as good as knowledge.  The multiplicative EKF fuses the star tracker '
             'and gyro and estimates the gyro bias as a state.  Knowledge error while imaging: '
             '<b>{know_err}°</b> (ADCS-003 asks for 0.015°).</p><p>The shading shows which sensor '
             'supplied the attitude at each moment.</p>',
             target=L('chart.knowledge_error'), chapter='Read the result', enter=(('page', 'estimation'),)),
        Step('Build the pointing budget',
             '<p>Requirements are written as a <b>budget</b>.  The pointing error is split into '
             'contributors (control, knowledge, alignment, timing), each either simulated or '
             'allocated, and they add by root sum of squares into where a pixel lands on the ground.'
             '</p><p>The Pointing Budget analysis flies one imaging strip and builds that budget.  Pick it '
             'from the menu beside Run, or let the tour run it.</p>',
             target=T('analysis-menu'), chapter='Budget', do=(('run', 'img_budget'),),
             do_label='Build the budget', wait=('result', 'img_budget')),
        Step('Where a pixel lands',
             '<p>APE <b>{ape}°</b> against ADCS-002\'s 0.1°.  Geolocation <b>{geo} m</b> against the 150 m '
             'of MIS-002.</p><p>Each bar is one contributor.  The tall ones say where engineering effort '
             'buys the most: a better star tracker, a stiffer mount, or tighter timing.</p>',
             target=L('chart.geolocation'), chapter='Budget', enter=(('page', 'pointing'),),
             demonstrates='A pointing and geolocation budget in ECSS-E-ST-60-10C terms, flown rather '
                          'than assumed: the kind of analysis a GNC engineer presents at a design review.'),
        Step('Open the loop',
             '<p>The linear analysis breaks the pointing loop open in discrete time at the flight '
             'software rate, including the sample-and-hold delay, and measures how far it is from '
             'instability.</p>',
             target=T('analysis-menu'), chapter='Margins', do=(('run', 'img_linear'),),
             do_label='Run the linear analysis', wait=('result', 'img_linear')),
        Step('Why the loop is stable, and by how much',
             '<p>Worst phase margin: <b>{pm}°</b>; worst gain margin: <b>{gm} dB</b>.  ADCS-014 asks for '
             '30° and 6 dB.</p><p>The last chart checks the linear model against the full simulation.  If '
             'the two disagreed, the margins would mean nothing.</p>',
             target=L('chart.bode_mag'), chapter='Margins', enter=(('page', 'frequency'),),
             demonstrates='ADCS-014 loop margins, with the linear model validated against the nonlinear '
                          'simulation.'),
        Step('Bode, Nichols, Nyquist: one loop, three views',
             'The same loop L(jω) is shown three ways.  Each one makes a different margin easy to '
             'read.  Rest on any chart for a moment to see what to look for, or open its lesson.',
             target=L('chart.nichols'), chapter='Margins'),
        Step('The same flight software, in C++',
             '<p>Here you choose where the flight software runs.  <b>C++</b> runs the flight software '
             'port as a separate process.  It exchanges the same byte-level messages over the same '
             'interface (the ICD) that a flight processor would.</p><p>A back-to-back test gate flies '
             'both implementations on identical inputs and requires every output to agree within '
             '1e-9.  The home page shows the latest result.</p>',
             target=T('control.fsw_target'), chapter='Flight software', enter=(('panel', 'control'),),
             demonstrates='SIM-004 and ADCS-009: one interface control document, two implementations, '
                          'and a test gate that proves they agree.'),
        Step('What this tour demonstrated',
             '<ul><li><b>Mode logic and guidance.</b> A mode manager, target tracking, momentum '
             'management.</li><li><b>Estimation.</b> A multiplicative EKF with bias estimation and an '
             'honesty check (NEES).</li><li><b>Requirements engineering.</b> A pointing and '
             'geolocation budget, and loop margins validated against simulation.</li><li><b>Flight '
             'software.</b> An ICD-defined interface with Python and C++ implementations held equal '
             'by a test gate.</li></ul><p>Your numbers: pointing error while imaging <b>{point_err}°</b>; '
             'budget APE <b>{ape}°</b> against 0.1°; geolocation <b>{geo} m</b> against 150 m; worst margins '
             '<b>{pm}°</b> and <b>{gm} dB</b> against 30° and 6 dB.</p>',
             chapter='Tour 2 · Complete', enter=(('panel', ''),)),
    ),
)


# =============================================================================== Wheel seizes
SEIZE = 'RefSat-6 mission: a wheel seizes in nadir pointing'


def _seize_facts(results):
    out = {}
    run = results.get('seize_run')
    if run is not None:
        r = run.nominal
        f = next((f for f in r.config.faults if f.key == 'wheel_failure'), None)
        if f is not None:
            out['onset_min'] = f'{f.start_s / 60:.0f}'
            out['wheel'] = str(f.wheel)
        from ..fsw.messages import FswEvent
        fault_t = [t for t, k, a, d in r.events if k == FswEvent.FAULT]
        if fault_t and f is not None:
            out['detect_s'] = f'{fault_t[0] - f.start_s:.0f}'
    d = results.get('seize_drill')
    if d is not None and d.drill is not None:
        out['drill_unit'] = d.drill.unit
    return out


SEIZE_TOUR = Tour(
    key='wheel',
    title='A wheel seizes',
    tagline='Fault protection on board, then the ground: telemetry, trends, and a hidden-fault drill.',
    role='Operations engineer on call',
    minutes=10,
    shows=('Fault injection and FDIR (detect, isolate, recover)', 'Event log and the timeline',
           'Telemetry as the ground receives it, and the link', 'Trending with limits and fits',
           'An anomaly drill, graded with a debrief'),
    recipes={
        'seize_run': Recipe('seize_run', SEIZE, label='A wheel seizes in nadir pointing'),
        'seize_drill': Recipe('seize_drill', SEIZE, 'AnomalyDrillAnalysis',
                              edits=(('analyses.AnomalyDrillAnalysis.difficulty', 'Quiet faults only'),
                                     ('analyses.AnomalyDrillAnalysis.number', 9)),
                              label='Anomaly drill #9'),
    },
    facts=_seize_facts,
    steps=(
        Step('Something will break',
             '<p>On orbit, hardware fails.  The flight software has to notice on its own, take the unit out '
             'of use and keep the spacecraft safe until the ground can act.  That is <b>FDIR</b>: fault '
             'detection, isolation and recovery.</p><p>In this tour a reaction wheel seizes during nadir '
             'pointing.  You will see FDIR respond, then work the problem as the ground would, from '
             'telemetry alone.</p>',
             chapter='Tour 3 · FDIR'),
        Step('Load the failure scenario',
             'Nadir pointing on three reaction wheels, with one set to seize partway through.',
             target=T('scenario'), chapter='Configure', do=(('scenario', SEIZE),), do_label='Load it for me',
             wait=('scenario', SEIZE)),
        Step('The fault, as injected',
             'Faults act on the <b>truth</b> side of the simulation only.  The flight software is not '
             'told.  It has to infer the failure from its sensors, as it would on orbit.  Here wheel '
             '{wheel} seizes at {onset_min} min.  Twelve fault types are available, and some of them '
             'trip nothing on board.',
             target=T('panel'), chapter='Configure', enter=(('panel', 'faults'),)),
        Step('Fly it',
             'Run the scenario.',
             target=T('run'), chapter='Fly', enter=(('panel', ''),), do=(('run', 'seize_run'),),
             do_label='Run it for me', wait=('result', 'seize_run')),
        Step('The moment it failed',
             'The diamonds on the timeline are events: red for faults, blue for the flight software, '
             'green for the ground team.  FDIR declared the fault <b>{detect_s} s</b> after the wheel '
             'seized.  That delay is the persistence time that stops a single noisy sample from '
             'tripping it.',
             target=T('timeline'), chapter='Detect', do=(('seek', 9),), do_label='Jump to the failure',
             demonstrates='ADCS-013: a failed wheel detected within 3 minutes and isolated.'),
        Step('Commanded against delivered',
             'Dashed is the torque the controller asked for and solid is what the wheel gave.  When the '
             'two part, FDIR has its signature: a wheel that no longer follows its command.',
             target=L('chart.actuator_wheels'), chapter='Detect', enter=(('page', 'actuators'),)),
        Step('Isolate, then recover',
             'The mode manager dropped to <b>SAFE</b> and the ADCS to sun-safe, a magnetic spin that '
             'keeps the array on the Sun using only the simplest hardware.  The wheel is marked isolated, '
             'so no later mode will use it.',
             target=L('chart.modes'), chapter='Isolate', enter=(('page', 'modes'),)),
        Step('The event log',
             'Every event and ground action in order.  Click a line to jump there.',
             target=T('log'), chapter='Isolate'),
        Step('What the ground actually saw',
             '<p>The ground never sees the simulation, only packets.  Real-time samples arrive during '
             'station passes, and the recorder holds the rest until a pass plays it back.  Values are '
             'quantised to their telemetry resolution.</p><p>Pick any parameter.  Gaps are times with no '
             'contact.</p>',
             target=T('telemetry-param'), chapter='The ground', enter=(('page', 'telemetry'),),
             do=(('telemetry', 'ADCS_ACTUATORS.wheel_h'),), do_label='Show the wheel momentum'),
        Step('Trends: where quiet faults show',
             'The operations console lists every trended parameter with its limits, its worst value, '
             'and when it first went out of limits.  Pick a row to see its trend, then fit a ramp or a '
             'step to find when a change began.',
             target=T('trends-table'), chapter='The ground', enter=(('page', 'trends'),)),
        Step('Now you are on call',
             '<p>A drill flies three orbits of routine imaging with a <b>hidden</b> fault.  This one is '
             'quiet: nothing on board trips.  While it is open, every page built from simulation truth '
             'is hidden, and you have only what the ground has.</p>',
             target=T('analysis-menu'), chapter='Drill', do=(('run', 'seize_drill'),),
             do_label='Start drill #9', wait=('result', 'seize_drill')),
        Step('Diagnose it',
             '<p>Look at the wheel drag rows in Trends: the flight software\'s own estimate of each '
             'wheel\'s friction torque.  One of them is creeping up, but it stays inside its limits.</p><p>Name the unit, the fault and the onset, then submit.  '
             '"Do it for me" fills in the true answer so you can see the debrief.</p>',
             target=T('drill-form'), chapter='Drill', enter=(('page', 'drill'),),
             do=(('drill_answer',), ('drill_submit',)), do_label='Fill and submit', wait=('graded',)),
        Step('The debrief',
             'The truth comes back.  The debrief scores the unit, the fault and the onset, describes the '
             'signature you should have seen, and says what the team would do next.  The truth pages '
             'return so you can check.',
             target=T('drill-debrief'), chapter='Drill',
             demonstrates='Anomaly resolution as practised in operations: timeline, signature, '
                          'root cause, next actions.'),
        Step('What this tour demonstrated',
             '<ul><li><b>FDIR.</b> Fault injection on the truth side only, onboard detection with '
             'persistence, isolation, and a safe mode that needs the least hardware.</li><li><b>Ground '
             'segment.</b> CCSDS-style packets through a modelled link, recorder playback, time '
             'correlation and quantisation.</li><li><b>Operations.</b> Limit checking, trending and '
             'fits, and a graded anomaly drill.</li></ul><p>Your numbers: wheel <b>{wheel}</b> seized at '
             '<b>{onset_min} min</b>, and fault protection declared it <b>{detect_s} s</b> later.  The drill hid '
             'a fault on <b>{drill_unit}</b>.</p><p>Every lesson behind this tour is in '
             '<b>Learn</b>: FDIR, fault signatures, trending, anomaly resolution.</p>',
             chapter='Tour 3 · Complete'),
    ),
)

TOURS = (BDOT_TOUR, IMAGING_TOUR, SEIZE_TOUR)
TOURS_BY_KEY = {t.key: t for t in TOURS}


def all_recipes() -> list[Recipe]:
    return [r for t in TOURS for r in t.recipes.values()]
