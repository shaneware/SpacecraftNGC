"""
The workspace page: top bar, left rail and its panels, the 3D view, the chart area, the
timeline, the learn drawer and the tour.  Each part is its own class; this file wires them
to one Session and handles the keyboard and the command palette.

    ┌ top bar: brand · scenario · undo/redo · Run ▾ · Stop · progress ······ Tour · Learn · ⌘K · theme ┐
    │rail│ panel (optional) │ 3D view · result · event log │ chart groups and pages                    │
    └ timeline: play · time · events, contacts, eclipses ──────────────────────────────────────────────┘
"""

from __future__ import annotations

import html

from nicegui import app, ui

from ..app.hints import hint
from ..app.tours import TOURS, TOURS_BY_KEY, all_recipes
from ..app.workspace import ANALYSIS_TYPES
from ..education.content import TOPICS
from ..scenarios import SCENARIOS
from .charts import PAGES
from .forms import learn, tour
from .learn import LearnDrawer
from .panels import RAIL, Panels
from .scene3d import Scene3D
from .session import Session
from .timeline import Timeline
from .tour import TourRunner
from .views import ChartArea, EventLog

RECIPES = {r.key: r for r in all_recipes()}
ANALYSIS_ORDER = list(ANALYSIS_TYPES)


def head():
    from . import theme
    ui.add_head_html(f'<style>{theme.css()}</style>'
                     '<link rel="stylesheet" href="/ngc-static/app.css">'
                     '<script src="/ngc-static/app.js"></script>')


class Shell:
    def __init__(self, session: Session, tour_key: str | None = None):
        self.s = s = session
        head()
        self.dark = ui.dark_mode(True)
        self._build_header()
        self._build_rail()
        self.learn = LearnDrawer(s)
        with ui.row().classes('w-full no-wrap gap-0 items-stretch').style('height: calc(100vh - 56px - 62px)'):
            self.panel_col = ui.column().classes('ngc-panel gap-0').style(
                'width: 360px; min-width: 360px; overflow-y: auto; height: 100%')
            with ui.column().classes('gap-3 q-pa-md').style(
                    'width: 440px; min-width: 380px; overflow-y: auto; height: 100%') as left:
                self.scene = Scene3D(s, height=340)
                self.status = ui.column().classes('w-full gap-2')
                self.log = EventLog(s)
            with ui.column().classes('gap-2 q-pa-md flex-1').style('overflow-y: auto; height: 100%; min-width: 0'):
                self.charts = ChartArea(s, self.start)
        with self.panel_col:
            self.panels = Panels(s, self.scene)
        with ui.footer().classes('ngc-footer q-pa-none').style('height: 62px'):
            self.timeline = Timeline(s)
        self.tour = TourRunner(s, self)
        self._palette = None
        ui.on('ngc_key', self._key)
        ui.on('ngc_palette', lambda e: self._palette_go(e.args.get('q', '')))
        ui.on('ngc_learn', self._learn)
        ui.on('ngc_seek', lambda e: s.seek_s(float((e.args or {}).get('x', 0)) * 60.0))
        s.on('run', self._run_state)
        s.on('result', self._status)
        s.on('config', self._config)
        s.on('view', self._view)
        s.on('drill', self._status)
        s.on('start', self.start)
        ui.timer(0.25, s.tick)
        ui.timer(0.1, s.step_play)
        self._view()
        self._status()
        self._run_state()
        ui.context.client.on_delete(s.cancel)
        if tour_key in TOURS_BY_KEY:
            ui.timer(0.8, lambda: self.tour.start(tour_key), once=True)

    # --- header -------------------------------------------------------------------------

    def _build_header(self):
        s = self.s
        with ui.header().classes('ngc-header items-center no-wrap gap-2 q-px-md'):
            with ui.link(target='/').classes('no-underline').style('color: inherit'):
                learn(ui.html('<span class="ngc-brand">Spacecraft<span class="dot">NGC</span></span>', sanitize=False),
                      'shell.home')
            ui.element('div').style('width:8px')
            self.scenario = ui.select(list(SCENARIOS), value=s.ws.m.scenario, with_input=True, label='Scenario',
                                      on_change=self._scenario).props('dense outlined options-dense')
            self.scenario.classes('w-80')
            learn(tour(self.scenario, 'scenario'), 'shell.scenario')
            self.undo = ui.button(icon='undo', on_click=s.ws.undo).props('flat round dense aria-label="Undo (Ctrl+Z)"')
            learn(tour(self.undo, 'undo'), 'shell.undo')
            self.redo = ui.button(icon='redo', on_click=s.ws.redo).props('flat round dense aria-label="Redo (Ctrl+Y)"')
            learn(tour(self.redo, 'redo'), 'shell.redo')
            ui.element('div').style('width:8px')
            with ui.button_group().props('unelevated rounded').classes('run-btn'):
                self.run_btn = ui.button('Run', icon='play_arrow', on_click=lambda: self.start()).props(
                    'unelevated no-caps color=primary')
                learn(tour(self.run_btn, 'run'), 'shell.run')
                menu_btn = ui.button(icon='arrow_drop_down').props('unelevated color=primary dense aria-label="Choose analysis"')
                learn(tour(menu_btn, 'analysis-menu'), 'shell.analysis_menu')
                with menu_btn:
                    with ui.menu().props('auto-close'):
                        for name in ANALYSIS_ORDER:
                            cls = ANALYSIS_TYPES[name]
                            with ui.menu_item(on_click=lambda n=name: self.start(n)):
                                with ui.row().classes('items-center no-wrap gap-2'):
                                    ui.icon(_icon(name)).classes('muted')
                                    ui.label(cls.name)
            self.stop_btn = ui.button(icon='stop', on_click=s.cancel).props(
                'unelevated round dense color=negative aria-label="Stop the run"')
            learn(self.stop_btn, 'shell.stop')
            with ui.column().classes('progress-wrap gap-0 q-ml-sm') as prog:
                learn(prog, 'shell.progress')
                self.progress = ui.linear_progress(value=0, show_value=False, size='6px').props('rounded color=primary')
                self.progress_text = ui.label('').classes('progress-text')
            ui.space()
            tb = ui.button('Tour', icon='school', on_click=self._tour_menu).props('flat no-caps')
            learn(tour(tb, 'tour-btn'), 'shell.tour')
            lb = ui.button('Learn', icon='menu_book', on_click=lambda: self.learn.toggle()).props('flat no-caps')
            learn(lb, 'shell.learn')
            kb = ui.button(icon='search', on_click=self.palette).props('flat round dense aria-label="Command palette (Ctrl+K)"')
            learn(kb, 'shell.palette')
            th = ui.button(icon='dark_mode', on_click=self._theme).props('flat round dense aria-label="Theme"')
            learn(th, 'shell.theme')
            self.theme_btn = th

    def _build_rail(self):
        s = self.s
        with ui.left_drawer(value=True, fixed=True, bordered=False).props('width=76 behavior=desktop').classes(
                'ngc-rail q-pa-none'):
            with ui.column().classes('items-center gap-1 q-pt-sm w-full'):
                self.rail_btns = {}
                for key, label, icon in RAIL:
                    with ui.element('div').classes('rail-btn').props(f'tabindex=0 role=button aria-label="{label}"') as b:
                        ui.icon(icon)
                        ui.label(label)
                    b.on('click', lambda k=key: s.set_view(panel='' if s.panel == k else k))
                    b.on('keydown.enter', lambda k=key: s.set_view(panel='' if s.panel == k else k))
                    learn(tour(b, f'rail-{key}'), f'panel.{key}')
                    self.rail_btns[key] = b

    # --- reactions --------------------------------------------------------------------------

    def _view(self):
        s = self.s
        for k, b in self.rail_btns.items():
            b.classes(add='active') if s.panel == k else b.classes(remove='active')
        self.panel_col.set_visibility(bool(s.panel))
        dark = s.theme == 'dark'
        if self.dark.value != dark:
            self.dark.value = dark
        self.theme_btn.props(f'icon={"light_mode" if dark else "dark_mode"}')

    def _config(self, what=None):
        s = self.s
        self.undo.set_enabled(s.ws.can_undo)
        self.redo.set_enabled(s.ws.can_redo)
        if self.scenario.value != s.ws.m.scenario:
            self._quiet_scenario = True
            self.scenario.value = s.ws.m.scenario
            self._quiet_scenario = False
        if s.result is None:
            self._status()

    def _scenario(self, e):
        if getattr(self, '_quiet_scenario', False) or not e.value or e.value == self.s.ws.m.scenario:
            return
        self.s.ws.apply_scenario(e.value)
        ui.notify(f'Loaded "{e.value}".  Ctrl+Z puts back what you had.', position='bottom')

    def _run_state(self):
        s, st = self.s, self.s.runs.state
        running = st.running
        name = ANALYSIS_TYPES[s.analysis_name].name
        self.run_btn.set_text('Running…' if running else ('Run' if s.analysis_name == 'SingleRun' else f'Run · {name}'))
        self.run_btn.set_enabled(not running)
        self.stop_btn.set_visibility(running)
        if running:
            self.progress.set_value(st.fraction)
            left = st.remaining()
            self.progress_text.set_text(f'{st.status or name} · {st.fraction * 100:.0f}%'
                                        + (f' · about {_fmt_s(left)} left' if left else ''))
        else:
            self.progress.set_value(1.0 if s.result is not None else 0.0)
            if s.error:
                self.progress_text.set_text('Run failed: ' + s.error.splitlines()[0][:80])
                ui.notify(s.error.splitlines()[0][:300], type='negative', multi_line=True, timeout=8000)
                s.error = ''
            elif s.result is not None:
                self.progress_text.set_text(f'✓ {s.result_label}')
            else:
                self.progress_text.set_text('Ready')

    def _status(self):
        s = self.s
        self.status.clear()
        with self.status:
            if s.result is None:
                scn = SCENARIOS.get(s.ws.m.scenario)
                with ui.element('div').classes('chart-card w-full'):
                    learn(ui.label(s.ws.m.scenario or 'Custom configuration').classes('card-title'), 'shell.scenario')
                    if scn is not None and getattr(scn, 'description', ''):
                        ui.label(scn.description).classes('card-sub q-mt-xs').style('white-space:pre-line')
                    bad = s.ws.problems()
                    for p in bad:
                        ui.label('▲ ' + p).classes('text-xs').style('color: var(--status-warning)')
                    with ui.row().classes('gap-1 q-mt-sm'):
                        m = s.ws.m
                        for lab, val in (('law', m.control if not m.mission.enabled else 'mode manager'),
                                         ('fidelity', m.fidelity), ('duration', 'mission plan' if m.mission.enabled
                                          else f'{m.duration_s / 60:.0f} min'),
                                         ('sensors', str(sum(x.enabled for x in m.sensors)))):
                            ui.html(f'<span class="stat-chip">{lab} <b>{html.escape(val)}</b></span>', sanitize=False)
                return
            if s.drill_open:
                with ui.element('div').classes('chart-card w-full'):
                    ui.label('Drill in progress').classes('card-title')
                    ui.label('Truth is hidden.  Diagnose from Telemetry and Trends, then submit on the Drill page.').classes(
                        'card-sub')
                return
            with ui.element('div').classes('chart-card w-full'):
                with ui.row().classes('w-full items-center no-wrap'):
                    ui.label(s.result_label).classes('card-title')
                    ui.space()
                    if s.replayed and s.result_recipe in RECIPES:
                        b = ui.button('Run it live', icon='bolt',
                                      on_click=lambda: self._live(s.result_recipe)).props('flat dense no-caps size=sm')
                        b.props('title="This result was replayed from a recording made with this build"')
                with ui.row().classes('gap-1 q-mt-xs'):
                    for label, value, key in s.kpis():
                        chip = ui.html(f'<span class="stat-chip">{label} <b>{html.escape(value)}</b></span>',
                                       sanitize=False)
                        learn(chip, key)
                summary = (s.result.summary or '').strip(' |')
                if summary:
                    ui.label(summary).classes('card-sub q-mt-xs')

    def _live(self, key):
        err = self.s.start_recipe(key, RECIPES[key], live=True)
        if err:
            ui.notify(err, type='warning')

    # --- actions ------------------------------------------------------------------------------

    def start(self, analysis: str | None = None):
        s = self.s
        key = self.tour.pending_recipe() if self.tour.active else None
        if key is not None and (analysis is None or RECIPES[key].analysis == analysis):
            err = s.start_recipe(key, RECIPES[key])
        else:
            if analysis:
                s.analysis_name = analysis
            err = s.start(analysis)
        if err:
            ui.notify(err, type='warning', multi_line=True)

    def act(self, action, tour_recipes=None):
        s = self.s
        kind, args = action[0], action[1:]
        if kind == 'scenario':
            s.ws.apply_scenario(args[0])
        elif kind == 'panel':
            s.set_view(panel=args[0])
        elif kind == 'page':
            s.set_view(page=args[0])
        elif kind == 'run':
            err = s.start_recipe(args[0], RECIPES[args[0]])
            if err:
                ui.notify(err, type='warning')
        elif kind == 'seek':
            s.seek_s(float(args[0]) * 60.0)
        elif kind == 'play':
            if s.result is not None:
                s.playing = True
                s.emit('view')
        elif kind == 'learn':
            self.learn.open(*args)
        elif kind == 'close_learn':
            self.learn.close()
        elif kind == 'telemetry':
            s.telemetry_param = args[0]
            s.set_view(page='telemetry')
            self.charts.render()
        elif kind == 'trend':
            s.trend_name, s.trend_fit = args[0], args[1] if len(args) > 1 else 'none'
            s.set_view(page='trends')
            self.charts.render()
        elif kind == 'drill_answer':
            if s.result is not None and s.result.drill is not None:
                s.set_view(page='drill')
                self.charts.fill_true_answer()
        elif kind == 'drill_submit':
            if s.drill_open:
                self.charts._grade()

    def _theme(self):
        self.s.set_view(theme='light' if self.s.theme == 'dark' else 'dark')

    def _learn(self, e):
        key = (e.args or {}).get('key', '')
        h = hint(key)
        if h and h.topic:
            self.learn.open(h.topic, h.section)

    def _key(self, e):
        k = (e.args or {}).get('k')
        s = self.s
        if k == 'palette':
            self.palette()
        elif k == 'undo':
            s.ws.undo()
        elif k == 'redo':
            s.ws.redo()
        elif k == 'run':
            self.start()
        elif k == 'play':
            self.timeline.toggle()
        elif k == 'next':
            s.seek_idx(s.idx + max(1, len(s.t) // 200))
        elif k == 'prev':
            s.seek_idx(s.idx - max(1, len(s.t) // 200))
        elif k == 'learn':
            self.learn.toggle()
        elif k == 'help':
            self._help()

    # --- tours, palette, help -------------------------------------------------------------------

    def _tour_menu(self):
        with ui.dialog() as dlg, ui.card().classes('ngc-card q-pa-lg').style('max-width: 820px; width: 90vw'):
            ui.label('Guided tours').classes('hero-title').style('font-size: 26px')
            ui.label('Each tour is an operational story told on the real app.  Use Next, or do each step yourself; '
                     'Esc leaves.').classes('muted')
            with ui.row().classes('w-full gap-3 no-wrap q-mt-md'):
                for i, t in enumerate(TOURS):
                    with ui.column().classes('tour-card flex-1 gap-1').on('click', lambda k=t.key: (dlg.close(),
                                                                                                     self.tour.start(k))):
                        ui.label(f'TOUR {i + 1} · {t.minutes} MIN').classes('tour-num')
                        ui.label(t.title).classes('card-title').style('font-size:17px')
                        ui.label(t.tagline).classes('card-sub')
        dlg.open()

    def _palette_go(self, q: str):
        """Text and Enter typed before the palette appeared: act on the top hit for that text."""
        if self._palette is None:
            return
        self._palette_show(q)
        if self._hits:
            self._palette_do(self._hits[0])

    def palette(self):
        if self._palette is not None:
            self._palette.open()
            return
        items = ([('Tour', t.title, ('tour', t.key)) for t in TOURS]
                 + [('Run', c.name, ('run', n)) for n, c in ANALYSIS_TYPES.items()]
                 + [('Scenario', n, ('scenario', n)) for n in SCENARIOS]
                 + [('Page', p.title, ('page', p.key)) for p in PAGES]
                 + [('Panel', label, ('panel', key)) for key, label, _ in RAIL]
                 + [('Lesson', t['title'], ('learn', k)) for k, t in TOPICS.items()])
        with ui.dialog().props('position=top') as dlg, ui.card().classes('ngc-card ngc-palette q-pa-sm').style(
                'width: 640px; max-width: 92vw; margin-top: 10vh'):
            inp = ui.input(placeholder='Type a scenario, analysis, page, lesson or tour…').props(
                'autofocus dense borderless').classes('w-full text-lg')
            results = ui.column().classes('w-full gap-0').style('max-height: 52vh; overflow-y: auto')

            def do(item):
                dlg.close()
                kind, arg = item[2]
                if kind == 'tour':
                    self.tour.start(arg)
                elif kind == 'run':
                    self.start(arg)
                elif kind == 'scenario':
                    self.s.ws.apply_scenario(arg)
                elif kind == 'page':
                    self.s.set_view(page=arg)
                elif kind == 'panel':
                    self.s.set_view(panel=arg)
                elif kind == 'learn':
                    self.learn.open(arg)

            def show(q=''):
                q = (q or '').lower().strip()
                hits = [it for it in items if all(w in (it[0] + ' ' + it[1]).lower() for w in q.split())][:40]
                results.clear()
                with results:
                    for it in hits:
                        with ui.row().classes('w-full items-center no-wrap q-px-sm q-py-xs cursor-pointer rail-like').on(
                                'click', lambda it=it: do(it)).style('border-radius:8px'):
                            ui.label(it[0]).classes('text-xs faint').style('width:64px')
                            ui.label(it[1]).classes('text-sm')
                self._hits = hits

            inp.on('update:model-value', lambda e: show(e.args))
            inp.on('keydown.enter', lambda: self._hits and do(self._hits[0]))
            show()
            self._palette_show, self._palette_do = show, do
        # 'autofocus' acts only when the input first mounts; focus it on every open so typing lands in it.
        # Clear it on close, not on open: app.js may already have typed into it by the time it shows.
        dlg.on('show', lambda: inp.run_method('focus'))
        dlg.on('hide', lambda: (inp.set_value(''), show('')))
        self._palette, self._palette_input = dlg, inp
        dlg.open()

    def _help(self):
        with ui.dialog() as dlg, ui.card().classes('ngc-card q-pa-lg'):
            ui.label('Keyboard').classes('panel-head')
            for keys, what in (('Ctrl K', 'command palette'), ('Ctrl Enter', 'run'), ('Space', 'play or pause'),
                               ('← →', 'step the timeline'), ('Ctrl Z / Ctrl Y', 'undo / redo'), ('L', 'lessons'),
                               ('Esc', 'close a bubble or leave a tour'), ('?', 'this help')):
                with ui.row().classes('items-center gap-3'):
                    ui.html(' '.join(f'<span class="kbd">{html.escape(k)}</span>' for k in keys.split(' / ')),
                            sanitize=False).style('min-width:140px')
                    ui.label(what).classes('text-sm')
            ui.label('Rest the pointer on anything (or focus it with Tab) to see what it is and why it matters.').classes(
                'text-xs muted q-mt-md')
        dlg.open()


def _icon(name: str) -> str:
    from .panels import _icon as icon
    return icon(ANALYSIS_TYPES[name])


def _fmt_s(s: float) -> str:
    s = int(round(s))
    return f'{s // 60}:{s % 60:02d}' if s >= 60 else f'{s} s'
