"""
Design-review report: one command that flies the analyses and writes what a review board
reads, as Markdown with PNG figures (and, if asked, the same as one HTML page).

    python -m spacecraft_ngc.report                         # everything, to docs/design-review/
    python -m spacecraft_ngc.report --fast                  # the requirement matrix's fast checks only
    python -m spacecraft_ngc.report --out DIR --html

Every number in the report is computed by this run, from this checkout: nothing is
pasted in.  The head of the report records the commit and whether the tree had changes,
so a number can always be traced to the code that made it.
"""

import argparse
import datetime as dt
import html
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]

BG, BG2, TEXT = '#1e1e2e', '#2a2a3e', '#cdd6f4'


# --------------------------------------------------------------------------- figures

def _figure(w=10.0, h=6.0):
    from matplotlib.figure import Figure
    return Figure(figsize=(w, h), dpi=110, facecolor=BG)


def _style(ax, title, ylabel):
    ax.set_facecolor(BG2)
    ax.set_title(title, color=TEXT, fontsize=8, pad=3)
    ax.tick_params(colors='#888899', labelsize=7)
    for spine in ax.spines.values():
        spine.set_edgecolor('#444466')
    ax.grid(True, color='#333355', linewidth=0.5, alpha=0.7)
    ax.set_ylabel(ylabel, color=TEXT, fontsize=7)


def _legend(ax, **kw):
    if ax.get_legend_handles_labels()[0]:
        ax.legend(fontsize=6, labelcolor=TEXT, facecolor=BG2, framealpha=0.4, **kw)


class Report:
    def __init__(self, out: Path):
        self.out = out
        self.fig_dir = out / 'figures'
        self.fig_dir.mkdir(parents=True, exist_ok=True)
        self.lines: list[str] = []

    def add(self, *text: str):
        self.lines.extend(text)

    def figure(self, fig, name: str, caption: str):
        fig.savefig(self.fig_dir / f'{name}.png', facecolor=fig.get_facecolor())
        self.add(f'![{caption}](figures/{name}.png)', '', f'*{caption}*', '')

    def text(self) -> str:
        return '\n'.join(self.lines) + '\n'


# --------------------------------------------------------------------------- sections

def _git() -> str:
    try:
        sha = subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], cwd=REPO, capture_output=True, text=True,
                             check=True).stdout.strip()
        dirty = subprocess.run(['git', 'status', '--porcelain'], cwd=REPO, capture_output=True, text=True,
                               check=True).stdout.strip()
        return f'commit {sha}' + (' with uncommitted changes' if dirty else '')
    except (OSError, subprocess.CalledProcessError):
        return 'not a git checkout'


def section_mission(rep: Report):
    from .mission import REFERENCE_MISSION as M
    rep.add('## 1. Mission', '', M.summary, '',
            f'Orbit: {M.orbit.sma_km - 6378.137:.0f} km, inclination {M.orbit.inc_deg:.2f}°.  Bus: {M.bus}.', '')


def section_requirements(rep: Report, fast: bool, log):
    from .verification import markdown, run_matrix
    rep.add('## 2. Requirements verification', '')
    rows = run_matrix(fast=fast, progress=log)
    n_pass, n_fail = sum(r.status == 'PASS' for r in rows), sum(r.status == 'FAIL' for r in rows)
    n_later = sum(r.requirement.check is None for r in rows)
    n_skip = len(rows) - n_pass - n_fail - n_later
    counts = {'pass': n_pass, 'fail': n_fail, 'not run': n_skip, 'verified in a later phase': n_later}
    rep.add(', '.join(f'{v} {k}' for k, v in counts.items() if v) +
            (' (fast checks only: `--fast`)' if fast else '') + '.', '', markdown(rows, title=False), '')
    return rows


def section_pointing(rep: Report):
    from .figures import pointing as pointing_page
    from .analysis.pointing_budget import RATE_REQ_DEG_S, RPE_REQ_DEG
    from .verification import _imaging_budget, _imaging_ensemble
    b, _ = _imaging_budget()
    e = _imaging_ensemble()
    rep.add('## 3. Pointing budget', '',
            'One 12° imaging strip on the flight layout (PID, MEKF), flown with every disturbance; '
            'simulated terms are measured, the rest are allocations.', '', b.markdown(), '',
            f'One strip\'s 3σ is nearly its largest sample, so the image-quality checks pool {len(e.strips)} '
            f'strips flown with independent noise ({e.n_samples} samples):', '',
            '| | Pooled 3σ | One strip alone (lowest to highest) | Limit |', '|---|---|---|---|',
            f'| APE (°) | {e.ape_3s_deg:.4f} | {"{:.4f} to {:.4f}".format(*e.spread(lambda s: s.ape_3s_deg))} | 0.1 |',
            f'| RPE over 10 s (°) | {e.rpe_3s_deg:.4f} | {"{:.4f} to {:.4f}".format(*e.spread(lambda s: s.rpe_3s_deg()))} '
            f'| {RPE_REQ_DEG:g} |',
            f'| LOS rate (°/s) | {e.rate_3s_deg_s:.4f} | {"{:.4f} to {:.4f}".format(*e.spread(lambda s: s.rate_3s_deg_s))} '
            f'| {RATE_REQ_DEG_S:.4f} |', '')
    fig = _figure(10, 7)
    pointing_page.draw(fig, b, _style, _legend)
    rep.figure(fig, 'pointing_budget', 'Line of sight on the focal plane, APE over the strip, '
                                       'geolocation contributors, RPE against window.')


def section_control(rep: Report, log):
    from .analysis.gain_design import design_gains
    from .analysis.linear import analyze
    from .figures import design as design_page, frequency as frequency_page
    from .fsw.modes import ModeConfig
    from .verification import flight_config
    cfg = flight_config(modes=ModeConfig())        # the mode manager's pointing law, as ADCS-014 analyzes it
    lin = analyze(cfg)
    rep.add('## 4. Control design', '', f'Pointing law: {lin.law}, at {1 / lin.dt:g} Hz.  ADCS-014 asks for '
            '6 dB gain margin and 30° phase margin on every axis, in discrete time.', '',
            '| Axis | Kp | Ki | Kd | GM (dB) | PM (°) | Crossover (rad/s) | Delay margin (s) | Bandwidth (rad/s) |',
            '|---|---|---|---|---|---|---|---|---|')
    for a in lin.axes:
        rep.add(f'| {a.axis} | {a.Kp:.3g} | {a.Ki:.3g} | {a.Kd:.3g} | {a.gm_upper_db:.1f} | {a.pm_deg:.0f} | '
                f'{a.w_crossover:.3f} | {a.delay_margin_s:.1f} | {a.bandwidth:.3f} |')
    rep.add('')
    fig = _figure(10, 7)
    frequency_page.draw(fig, lin, _style, _legend)
    rep.figure(fig, 'loop_margins', 'Open loop L, sensitivity S and complementary sensitivity T, per axis.')
    log('gain trade: margins, then 4 imaging strips per design, then 8 fresh strips for the winner')
    trade = design_gains(cfg)
    rep.add('### Gain trade for pointing accuracy', '', trade.markdown(), '')
    fig = _figure(10, 4)
    design_page.draw(fig, None, trade, _style, _legend)
    rep.figure(fig, 'gain_trade', 'APE 3σ against PID bandwidth for each damping ratio.')


def section_sizing(rep: Report, log):
    from .analysis.sizing import size_actuators
    from .figures import design as design_page
    from .verification import flight_config
    log('sizing: one orbit of disturbances and a detumble')
    s = size_actuators(flight_config(), 'B')
    t = s.tightest
    rep.add('## 5. Actuator sizing', '', s.markdown(), '',
            f'Tightest: {t.item}, {t.margin * 100:.0f}%.', '')
    fig = _figure(10, 3.6)
    design_page.draw(fig, s, None, _style, _legend)
    rep.figure(fig, 'sizing', 'Margin of each demand against the Phase A, B and C lines.')


def section_campaigns(rep: Report):
    from .analysis.tipoff import CORNERS
    from .verification import TIPOFF_RUNS, _calibration_campaign, _nees_ensemble, _tipoff_campaign
    rep.add('## 6. Monte Carlo campaigns', '')
    mc, s = _tipoff_campaign()
    rep.add('### Separation recovery (ADCS-017)', '', s.text() + '.', '')
    fig = _figure(10, 3.4)
    ax1, ax2 = fig.subplots(1, 2)
    fig.subplots_adjust(wspace=0.3, left=0.07, right=0.98, bottom=0.15, top=0.88)
    # One dot per run: 27 values are few enough to show each one, and a histogram's bins hide where the
    # lowest runs are.  Random draws and the rate-box corners on their own rows.
    random_c, corner_c = '#89b4fa', '#f9e2af'
    _style(ax1, 'Lowest charge per separation', '')
    jitter = np.random.default_rng(0).uniform(-0.12, 0.12, len(s.soc_min))
    n_rand = TIPOFF_RUNS
    ax1.plot(s.soc_min[:n_rand], 1 + jitter[:n_rand], 'o', color=random_c, markersize=4,
             label=f'{n_rand} random tip-offs')
    ax1.plot(s.soc_min[n_rand:], jitter[n_rand:], 's', color=corner_c, markersize=4,
             label=f'{len(CORNERS)} corners of the ±rate box')
    ax1.axvline(s.trip, color='#f38ba8', linestyle='--', linewidth=0.9, label=f'safe-mode trip {s.trip:.2f}')
    ax1.set_yticks([0, 1], ['corners', 'random'], fontsize=7)
    ax1.set_ylim(-0.6, 1.6)
    ax1.set_xlabel('lowest state of charge in the run', color=TEXT, fontsize=7)
    _legend(ax1, loc='lower right')
    _style(ax2, 'Battery, all separations', 'state of charge')
    for i, r in enumerate(mc.runs):
        ax2.plot(r.t / 3600, r.soc, color=random_c if i < n_rand else corner_c, linewidth=0.6, alpha=0.7)
    ax2.axhline(s.trip, color='#f38ba8', linestyle='--', linewidth=0.9)
    ax2.set_xlabel('hours after separation', color=TEXT, fontsize=7)
    rep.figure(fig, 'tipoff', 'Tip-off Monte Carlo: the lowest charge in each run, and every battery history.  '
                              'A run ends when the ground commands commissioning in a contact (phase 2 complete) '
                              'or after 3 orbits.')

    cal = _calibration_campaign()
    rep.add('### Ground calibration of flight unit 7 (ADCS-011, ADCS-012)', '',
            '| Draw | Magnetometer residual 3σ (nT) | Gyro K worst element (%) | Star-tracker rate pairs |',
            '|---|---|---|---|')
    for i, c in enumerate(cal):
        rep.add(f'| {i + 1} | {c["mag_after"]:.0f} | {c["K_after"] * 100:.3f} | {c["gyro"].n_pairs} |')
    rep.add('', f'Uncalibrated: {cal[0]["mag_before"]:.0f} nT and {cal[0]["K_before"] * 100:.2f}%.', '')

    e = _nees_ensemble()
    rep.add('### Filter consistency (SIM-003)', '',
            f'{e.n_runs} runs of the nadir hold: ensemble-average attitude NEES {e.mean:.2f} for 3 degrees of '
            f'freedom; {e.in_band * 100:.0f}% of samples inside the 95% band '
            f'[{e.lo[-1]:.2f}, {e.hi[-1]:.2f}].', '')
    fig = _figure(10, 3)
    ax = fig.subplots()
    fig.subplots_adjust(left=0.07, right=0.98, bottom=0.17, top=0.88)
    _style(ax, f'Ensemble NEES over {e.n_runs} runs, with the χ²(3N)/N 95% band', 'NEES')
    ax.fill_between(e.t / 60, e.lo, e.hi, color='#f9e2af', alpha=0.25, label='95% band')
    ax.plot(e.t / 60, e.anees, color='#f9e2af', linewidth=0.9, label='mean of the runs')
    ax.axhline(3.0, color=TEXT, linestyle='--', linewidth=0.7, label='3 (expected)')
    ax.set_xlabel('minutes', color=TEXT, fontsize=7)
    _legend(ax, ncol=3)
    rep.figure(fig, 'nees', 'Ensemble attitude NEES of the MEKF.')


# --------------------------------------------------------------------------- HTML

def to_html(md: str, title: str) -> str:
    """The few Markdown forms this report uses (headings, tables, images, emphasis, paragraphs)."""
    out, table = [], []

    def inline(s: str) -> str:
        s = html.escape(s, quote=False)
        s = re.sub(r'\*\*(.+?)\*\*', r'<b>\1</b>', s)
        s = re.sub(r'(?<![\w*])\*(?!\s)(.+?)(?<!\s)\*(?![\w*])', r'<i>\1</i>', s)
        return re.sub(r'`(.+?)`', r'<code>\1</code>', s)

    def flush():
        if table:
            head, body = table[0], [r for r in table[2:]]
            out.append('<table><tr>' + ''.join(f'<th>{inline(c)}</th>' for c in head) + '</tr>')
            out.extend('<tr>' + ''.join(f'<td>{inline(c)}</td>' for c in r) + '</tr>' for r in body)
            out.append('</table>')
            table.clear()

    for line in md.splitlines():
        if line.startswith('|'):
            table.append([c.strip() for c in line.strip('|').split('|')])
            continue
        flush()
        if m := re.match(r'(#+) (.*)', line):
            n = len(m.group(1))
            out.append(f'<h{n}>{inline(m.group(2))}</h{n}>')
        elif m := re.match(r'!\[(.*)\]\((.*)\)', line):
            out.append(f'<img src="{html.escape(m.group(2))}" alt="{html.escape(m.group(1))}">')
        elif line.strip():
            out.append(f'<p>{inline(line)}</p>')
    flush()
    css = ('body{font-family:system-ui,sans-serif;max-width:1100px;margin:2em auto;padding:0 1em;line-height:1.45}'
           'table{border-collapse:collapse;margin:1em 0;font-size:0.85em}td,th{border:1px solid #bbb;padding:3px 7px}'
           'th{background:#eee}img{max-width:100%}code{background:#f3f3f3;padding:0 3px}')
    return (f'<!DOCTYPE html>\n<html><head><meta charset="utf-8"><title>{html.escape(title)}</title>'
            f'<style>{css}</style></head><body>\n' + '\n'.join(out) + '\n</body></html>\n')


# --------------------------------------------------------------------------- main

def main(argv) -> int:
    parser = argparse.ArgumentParser(prog='python -m spacecraft_ngc.report', description=__doc__.split('\n\n')[0])
    parser.add_argument('--out', default=str(REPO / 'docs' / 'design-review'), help='output folder')
    parser.add_argument('--fast', action='store_true', help='requirement matrix: only the checks that take seconds')
    parser.add_argument('--html', action='store_true', help='also write report.html')
    args = parser.parse_args(argv)
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    from .mission import REFERENCE_MISSION
    t0 = time.time()

    def log(msg):
        print(f'[{time.time() - t0:5.0f} s] {msg}', flush=True)

    rep = Report(Path(args.out))
    title = f'{REFERENCE_MISSION.name} ADCS design review'
    rep.add(f'# {title}', '', f'Generated {dt.datetime.now():%Y-%m-%d %H:%M} by `python -m spacecraft_ngc.report` '
            f'from {_git()}.', '')
    section_mission(rep)
    rows = section_requirements(rep, args.fast, log)
    log('pointing budget')
    section_pointing(rep)
    section_control(rep, log)
    section_sizing(rep, log)
    log('campaigns: tip-off, calibration, NEES')
    section_campaigns(rep)
    md = rep.text()
    (rep.out / 'report.md').write_text(md, encoding='utf-8', newline='\n')
    log(f'wrote {rep.out / "report.md"}')
    if args.html:
        (rep.out / 'report.html').write_text(to_html(md, title), encoding='utf-8', newline='\n')
        log(f'wrote {rep.out / "report.html"}')
    return 1 if any(r.status == 'FAIL' for r in rows) else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
