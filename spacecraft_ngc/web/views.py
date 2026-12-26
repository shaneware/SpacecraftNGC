"""
The chart area: group and page tabs, chart cards, and the pages that are more than charts
(Telemetry, Trends, Drill, Calibration).

A chart card is one chart with its title, the numbers that matter as chips, a one-line
subtitle and its learn key; hovering it explains the chart.  Time-series cards share the
time axis: hover one and a crosshair appears on all, click one and the timeline jumps there.
"""

from __future__ import annotations

import html
import math

import numpy as np
from nicegui import ui

from ..analysis import ANALYSES
from ..ops import drills
from .charts import GROUPS, PAGES, PAGES_BY_KEY, flight, operations as ops
from .charts.common import Chart
from .forms import learn, tour

CONFIG = {'displaylogo': False, 'responsive': True, 'scrollZoom': False,
          'modeBarButtonsToRemove': ['lasso2d', 'select2d', 'autoScale2d', 'toggleSpikelines']}
ANALYSIS_FOR_PAGE = {'frequency': 'LinearAnalysis', 'pointing': 'PointingBudgetAnalysis', 'design': 'SizingAnalysis',
                     'lifetime': 'LifetimeAnalysis', 'drill': 'AnomalyDrillAnalysis'}
ANALYSIS_NAMES = {a.__name__: a.name for a in ANALYSES}


def figure_dict(fig, height: int) -> dict:
    d = fig.to_plotly_json()
    d['layout']['height'] = height
    d['config'] = CONFIG
    return d


def chart_card(c: Chart, on_seek=None):
    """One card.  Returns the card element."""
    with ui.element('div').classes('chart-card w-full') as card:
        card.props(f'data-learn="{c.learn or c.key}" data-ts="{1 if c.timeseries and c.fig is not None else 0}"')
        with ui.row().classes('w-full items-center no-wrap gap-1'):
            ui.label(c.title).classes('card-title')
            ui.icon('info_outline').classes('learn-now').props('tabindex=0 role=button aria-label="What is this?"')
            ui.space()
            for label, value in c.stats:
                ui.html(f'<span class="stat-chip">{html.escape(label)} <b>{html.escape(value)}</b></span>',
                        sanitize=False)
        if c.subtitle:
            ui.label(c.subtitle).classes('card-sub')
        if c.fig is None:
            ui.label(c.empty).classes('empty-card')
        else:
            p = ui.plotly(figure_dict(c.fig, c.height)).classes('w-full')
            p.style(f'height:{c.height}px')
    return card


def empty_page(text: str, action_label: str = '', action=None, icon: str = 'insights'):
    with ui.column().classes('w-full items-center justify-center gap-3 q-pa-xl ngc-card empty-state'):
        ui.icon(icon).classes('text-5xl').style('color: var(--accent)')
        ui.label(text).classes('text-center muted').style('max-width: 520px; line-height:1.5')
        if action is not None:
            ui.button(action_label, icon='play_arrow', on_click=action).props('unelevated no-caps color=primary')


class ChartArea:
    def __init__(self, session, start_analysis):
        self.s = session
        self.start_analysis = start_analysis       # (analysis class name) -> None
        self._cache: dict = {}
        self._group = 'Flight'
        with ui.column().classes('w-full gap-2'):
            with ui.row().classes('w-full items-center gap-1'):
                self.group_row = ui.row().classes('gap-1')
                ui.space()
                self.result_badge = ui.html('', sanitize=False).classes('text-xs muted')
            self.page_row = ui.row().classes('w-full gap-1 page-row')
            self.body = ui.column().classes('w-full gap-3').props('id=charts-root')
        session.on('result', self._on_result)
        session.on('view', self._on_view)
        session.on('drill', self.render)
        self._last_view = (None, None)
        self.render()

    # --- tabs ---------------------------------------------------------------------------

    def _visible_pages(self):
        s = self.s
        return [p for p in PAGES if not (s.drill_open and p.truth)]

    def _tabs(self):
        s = self.s
        page = PAGES_BY_KEY[s.page]
        self._group = page.group
        self.group_row.clear()
        with self.group_row:
            for g in GROUPS:
                pages = [p for p in self._visible_pages() if p.group == g]
                if not pages:
                    continue
                b = ui.button(g, on_click=lambda g=g: self._pick_group(g)).props(
                    f'flat dense no-caps size=sm {"color=primary" if g == self._group else "text-color=grey-6"}')
                b.classes('text-xs').style('letter-spacing:.08em; font-weight:700')
                tour(b, f'group-{g.lower()}')
        self.page_row.clear()
        with self.page_row:
            for p in self._visible_pages():
                if p.group != self._group:
                    continue
                has = s.result is not None and p.has(s.result)
                active = p.key == s.page
                b = ui.button(p.title, icon=p.icon, on_click=lambda k=p.key: s.set_view(page=k))
                b.props(f'no-caps dense {"unelevated color=primary" if active else "flat"}').classes('q-px-sm')
                if not has and not active:
                    b.style('opacity:.55')
                learn(tour(b, f'page-{p.key}'), f'page.{p.key}')
        r = s.result
        if r is None:
            self.result_badge.set_content('')
        else:
            how = 'replayed from a recording' if s.replayed else 'flown in this session'
            self.result_badge.set_content(f'{html.escape(s.result_label)} · {how}')

    def _pick_group(self, g):
        first = next((p for p in self._visible_pages() if p.group == g and self.s.result is not None
                      and p.has(self.s.result)), None) or next(p for p in self._visible_pages() if p.group == g)
        self.s.set_view(page=first.key)

    def _on_result(self):
        self._cache.clear()
        self.render()

    def _on_view(self):
        view = (self.s.page, self.s.theme)
        if view != self._last_view:
            self.render()

    # --- pages ----------------------------------------------------------------------------

    def charts(self, key: str) -> list[Chart]:
        s = self.s
        ck = (key, s.theme, id(s.result))
        if ck not in self._cache:
            self._cache[ck] = PAGES_BY_KEY[key].build(s.result, s.theme)
        return self._cache[ck]

    def render(self):
        s = self.s
        if s.drill_open and PAGES_BY_KEY[s.page].truth:
            s.page = 'drill'
        self._last_view = (s.page, s.theme)
        self._tabs()
        self.body.clear()
        page = PAGES_BY_KEY[s.page]
        with self.body:
            if s.result is None and page.key not in ('drill',):
                if page.group == 'Analysis':
                    self._analysis_empty(page)
                else:
                    empty_page('Nothing flown yet.  Press Run (Ctrl+Enter) to fly this configuration, or take a '
                               'guided tour from the Tour button.', 'Run', lambda: self.start_analysis('SingleRun'),
                               icon='rocket_launch')
                return
            if page.key == 'telemetry':
                self._telemetry()
            elif page.key == 'trends':
                self._trends()
            elif page.key == 'drill':
                self._drill()
            elif page.key == 'calibration':
                self._calibration()
            elif not page.has(s.result):
                self._analysis_empty(page)
            else:
                self._grid(self.charts(page.key))

    def _grid(self, charts):
        with ui.element('div').classes('w-full').style(
                'display:grid; grid-template-columns: repeat(auto-fit, minmax(460px, 1fr)); gap: 12px'):
            for c in charts:
                chart_card(c)

    def _analysis_empty(self, page):
        name = ANALYSIS_FOR_PAGE.get(page.key)
        if name is None:
            empty_page('This run has nothing for this page.')
            return
        label = ANALYSIS_NAMES[name]
        extra = ' (or Gain Design)' if page.key == 'design' else ''
        empty_page(f'This page shows the {label} analysis{extra}.  It uses the configuration as it is now.',
                   f'Run {label}', lambda: self.start_analysis(name), icon=page.icon)

    # --- telemetry --------------------------------------------------------------------------

    def _telemetry(self):
        s, r = self.s, self.s.nominal
        fields = ops.telemetry_fields(r)
        if s.result.data_budget is not None:
            ui.label('Two-day data budget').classes('section-title')
            self._grid(ops.data_budget(s.result.data_budget, s.theme))
            ui.label('The run').classes('section-title')
        if fields:
            if s.telemetry_param not in fields:
                s.telemetry_param = 'EPS.soc' if 'EPS.soc' in fields else fields[0]
            with ui.row().classes('w-full items-center gap-2'):
                sel = ui.select(fields, value=s.telemetry_param, with_input=True, label='Parameter',
                                on_change=lambda e: self._set_param(e.value)).props('dense outlined options-dense')
                sel.classes('w-80')
                learn(tour(sel, 'telemetry-param'), 'chart.telemetry_param')
                ui.label('Type to search the packet definitions.').classes('text-xs faint')
        self._grid(ops.telemetry(s.result, s.theme, s.telemetry_param))
        ev = ops.ground_events(r)
        if ev:
            with ui.element('div').classes('chart-card w-full'):
                learn(ui.label(f'Events received on the ground ({len(ev)})').classes('card-title'), 'chart.ground_events')
                rows = [dict(t=ops.hms(e['t']), text=e['text'], counter=e['counter'],
                             kind='■ fault' if e['kind'] == 'fault' else 'event') for e in ev]
                ui.table(rows=rows, columns=[dict(name='t', label='Time', field='t', align='left'),
                                             dict(name='kind', label='', field='kind', align='left'),
                                             dict(name='text', label='Event', field='text', align='left'),
                                             dict(name='counter', label='#', field='counter')],
                         row_key='counter', pagination=8).props('dense flat').classes('w-full')

    def _set_param(self, v):
        self.s.telemetry_param = v
        self.render()

    # --- trends -------------------------------------------------------------------------------

    def _trends(self):
        s, r = self.s, self.s.nominal
        trends, rows = ops.trend_rows(r)
        if not trends:
            empty_page('No housekeeping reached the ground in this run, so there is nothing to trend.  Fly mission '
                       'phases with a ground station in view (Mission panel), or a scenario that does, such as '
                       '"RefSat-6 mission: a wheel seizes in nadir pointing".', icon='monitor_heart')
            return
        names = [x.name for x in trends]
        if s.trend_name not in names:
            s.trend_name = names[0]
        for row in rows:
            row['status_text'] = {'OK': '✓ OK', 'YELLOW': '▲ yellow', 'RED': '■ red'}.get(row['status'], row['status'])
        with ui.element('div').classes('chart-card w-full') as card:
            tour(card, 'trends-table')
            with ui.row().classes('w-full items-center'):
                learn(ui.label('Limit table').classes('card-title'), 'chart.limit_table')
                ui.space()
                ui.label('Pick a row to trend it').classes('text-xs faint')
            cols = [dict(name='name', label='Parameter', field='name', align='left'),
                    dict(name='unit', label='Unit', field='unit', align='left'),
                    dict(name='now', label='Now', field='now'), dict(name='worst', label='Worst', field='worst'),
                    dict(name='yellow', label='Yellow', field='yellow'), dict(name='red', label='Red', field='red'),
                    dict(name='status_text', label='Status', field='status_text', align='left'),
                    dict(name='ever', label='Ever', field='ever', align='left'),
                    dict(name='first', label='First out', field='first')]
            t = ui.table(rows=rows, columns=cols, row_key='name', selection='single',
                         on_select=lambda e: self._pick_trend(e.selection)).props('dense flat')
            t.classes('w-full')
            t.selected = [row for row in rows if row['name'] == s.trend_name]
            t.add_slot('body-cell-status_text', '''
                <q-td :props="props"><span :style="{color: props.row.status === 'RED' ? 'var(--status-critical)'
                  : props.row.status === 'YELLOW' ? 'var(--status-warning)' : props.row.status === 'OK'
                  ? 'var(--status-good)' : 'var(--muted)', fontWeight: 600}">{{ props.value }}</span></q-td>''')
        x = trends[names.index(s.trend_name)]
        with ui.row().classes('w-full items-center gap-2'):
            fit = ui.toggle({'none': 'No fit', 'line': 'Line', 'ramp': 'Ramp from…', 'step': 'Step at…'},
                            value=s.trend_fit, on_change=lambda e: self._set_fit(e.value)).props('dense no-caps')
            learn(fit, 'chart.trend')
        charts, note = ops.trend(r, x, s.theme, s.trend_fit)
        if note:
            charts[0].stats.append(('fit', note))
        self._grid(charts)

    def _pick_trend(self, selection):
        if selection:
            self.s.trend_name = selection[0]['name']
            self.render()

    def _set_fit(self, v):
        self.s.trend_fit = v
        self.render()

    # --- drill ----------------------------------------------------------------------------------

    def _drill(self):
        s = self.s
        res = s.result
        if res is None or res.drill is None:
            empty_page('An anomaly drill flies three orbits of routine operations with a hidden fault.  While it is '
                       'open you see only what the ground sees (Telemetry and Trends), then you name the unit, the '
                       'fault and when it began, and get a graded debrief.', 'Start a drill',
                       lambda: self.start_analysis('AnomalyDrillAnalysis'), icon='emergency')
            return
        d, cfg = res.drill, res.nominal.config
        quiet = d.difficulty != 'Any fault'
        with ui.element('div').classes('ngc-card q-pa-md w-full'):
            ui.label(f'Drill #{d.number}: you are on call').classes('card-title')
            ui.label(f'RefSat-6 has flown {d.duration_s / 60:.0f} minutes of routine imaging operations, and '
                     'something has gone wrong with one unit or with the bus.'
                     + ('  This one is quiet: nothing on board will have tripped.' if quiet else '')
                     + '  Work from Telemetry and Trends only; the truth pages return when you submit.  Build a '
                       'timeline, list what changed, and find the one cause that explains every symptom.'
                     ).classes('card-sub').style('font-size:13.5px')
        units = drills.unit_choices(len(cfg.wheels.wheels), len(cfg.magnetorquers.rods))
        faults = drills.fault_choices()
        with ui.element('div').classes('chart-card w-full') as form:
            tour(form, 'drill-form')
            learn(ui.label('Diagnosis').classes('card-title'), 'drill.form')
            done = s.drill_grade is not None
            with ui.row().classes('w-full gap-3 items-start q-mt-sm'):
                self._unit = ui.select(units, label='Unit').props('dense outlined').classes('w-48')
                self._fault = ui.select({k: lab for k, lab in faults}, label='Fault').props(
                    'dense outlined').classes('w-72')
                self._onset = ui.input('Onset', placeholder='h:mm:ss or minutes').props('dense outlined').classes('w-44')
                b = ui.button('Submit diagnosis', icon='send', on_click=self._grade).props('unelevated no-caps color=primary')
                b.set_enabled(not done)
                for el in (self._unit, self._fault, self._onset):
                    el.set_enabled(not done)
            self._err = ui.label('').style('color: var(--status-critical)')
            if done:
                g = s.drill_grade
                ans = getattr(self, '_answer', None)
                if ans:
                    self._unit.value, self._fault.value, self._onset.value = ans
        if s.drill_grade is not None:
            g = s.drill_grade
            heads = ('What it looked like', 'Timeline', 'What the team would do next')
            with ui.element('div').classes('chart-card w-full') as deb:
                tour(deb, 'drill-debrief')
                with ui.row().classes('items-center gap-2'):
                    learn(ui.label('Debrief').classes('card-title'), 'drill.debrief')
                    ui.html(f'<span class="stat-chip">score <b>{g.total} / 100</b></span>', sanitize=False)
                text = []
                for line in g.debrief:
                    esc = html.escape(line)
                    text.append(f'<div class="card-title q-mt-sm">{esc}</div>' if line in heads or line.startswith('Total ')
                                else f'<div>{esc}</div>')
                ui.html('<div class="mono" style="font-size:12.5px; line-height:1.55; white-space:pre-wrap">'
                        + ''.join(text) + '</div>', sanitize=False)

    def fill_true_answer(self):
        d = self.s.result.drill
        self._answer = (d.unit, d.fault.key, ops.hms(d.onset_s))
        self._unit.value, self._fault.value, self._onset.value = self._answer

    def _grade(self):
        s = self.s
        try:
            onset = drills.parse_time(self._onset.value or '')
        except ValueError as e:
            self._err.set_text(str(e))
            return
        if not self._unit.value or not self._fault.value:
            self._err.set_text('Choose a unit and a fault.')
            return
        self._answer = (self._unit.value, self._fault.value, self._onset.value)
        g = drills.grade(s.result.drill, drills.Answer(self._unit.value, self._fault.value, onset), s.result.nominal)
        s.drill_grade = g
        s.emit('drill')
        s.emit('result_truth')

    # --- calibration ----------------------------------------------------------------------------

    def _calibration(self):
        s = self.s
        key = ('calibration', s.theme, id(s.result))
        if key not in self._cache:
            self._cache[key] = flight.calibration(s.result, s.theme)
        charts, fits, notes = self._cache[key]
        if fits is None:
            # No fit was made; the builder's chart carries the reason.
            empty_page(charts[0].empty if charts else 'Nothing to calibrate in this run.', icon='tune')
            return
        with ui.row().classes('w-full items-center gap-3 ngc-card q-pa-sm'):
            ui.icon('upload').classes('text-xl').style('color: var(--accent)')
            unit = fits[2] if fits else None
            if unit is None:
                ui.label('This run flew a new unit (Sensors panel: hardware unit blank): its errors will not repeat, '
                         'so there is nothing to upload.').classes('text-sm muted')
            else:
                ui.label(f'Fitted on hardware unit {unit} on the first 60% of the run, graded on the rest.').classes('text-sm')
                ui.space()
                b = ui.button('Upload to the flight software', on_click=lambda: self._upload(fits)).props(
                    'unelevated no-caps color=primary')
                learn(b, 'sensors.calibration')
            if s.uploaded_note:
                ui.label(s.uploaded_note).classes('text-xs').style('color: var(--status-good)')
        if notes:
            ui.label(' · '.join(notes)).classes('text-xs muted')
        self._grid(charts)

    def _upload(self, fits):
        from ..fsw.calibration import SensorCalibration
        mag, gyro, unit = fits
        parts = ' and '.join(p for p, f in (('magnetometer', mag), ('gyro', gyro)) if f is not None)
        cal = SensorCalibration.from_fits(mag, gyro, f'{parts} fit on hardware unit {unit}')
        self.s.ws.set('calibration', cal)
        self.s.uploaded_note = f'✓ Uploaded: {cal.source}.  Later runs apply it (Sensors panel).'
        ui.notify(self.s.uploaded_note, type='positive')
        self.render()


class EventLog:
    """Flight-software events and ground actions; click one to jump there."""

    def __init__(self, session):
        self.s = session
        self.show_nav = False
        with ui.element('div').classes('chart-card w-full') as card:
            tour(card, 'log')
            with ui.row().classes('w-full items-center no-wrap'):
                learn(ui.label('Event log').classes('card-title'), 'page.log')
                ui.space()
                sw = ui.switch('navigation', value=False, on_change=lambda e: self._nav(e.value)).props('dense size=xs')
                sw.classes('text-xs muted')
            self.body = ui.column().classes('w-full gap-0').style('max-height: 300px; overflow-y: auto')
        session.on('result', self.render)
        session.on('drill', self.render)
        self.render()

    def _nav(self, v):
        self.show_nav = v
        self.render()

    def render(self):
        s = self.s
        self.body.clear()
        with self.body:
            if s.result is None:
                ui.label('Events appear here after a run.').classes('text-xs faint q-pa-sm')
                return
            if s.drill_open:
                rows = [dict(t=e['t'], text=e['text'], kind=e['kind']) for e in ops.ground_events(s.nominal)]
                ui.label('During a drill: only events the ground has received.').classes('text-xs faint')
            else:
                rows = ops.event_log(s.nominal)
            hidden = 0 if self.show_nav else sum(r['kind'] == 'nav' for r in rows)
            rows = [r for r in rows if self.show_nav or r['kind'] != 'nav']
            if not rows:
                ui.label(f'No events.  {hidden} navigation events are hidden: switch on "navigation" to see them.'
                         if hidden else 'No events.').classes('text-xs faint q-pa-sm')
            for r in rows[:400]:
                colour = {'fault': 'var(--status-critical)', 'ground': 'var(--series-6)'}.get(r['kind'], 'var(--muted)')
                mark = {'fault': '■', 'ground': '◆'}.get(r['kind'], '•')
                with ui.row().classes('w-full no-wrap gap-2 items-start cursor-pointer log-row').on(
                        'click', lambda t=r['t']: s.seek_s(t)):
                    ui.label(ops.hms(r['t'])).classes('mono text-xs faint').style('min-width:58px')
                    ui.label(mark).style(f'color:{colour}; font-size:11px')
                    ui.label(r['text']).classes('text-xs').style('line-height:1.35')
