"""
The home page: what this project is, the three guided tours, and the evidence (requirements
verified, tests, the C++ back-to-back gate) generated from the last verification run.  It is
the page a reviewer lands on, so it leads with the tours and backs each claim with a number.
"""

from __future__ import annotations

import html

from nicegui import ui

from ..app.evidence import evidence
from ..app.tours import TOURS
from .forms import learn
from .scene3d import Scene3D
from .session import Session
from .shell import head

ARCHITECTURE = '''flowchart LR
  subgraph Truth["Truth simulation (Python)"]
    D[Rigid-body dynamics<br/>orbit with J2] --> E[Environment<br/>IGRF · Sun · drag · SRP]
    E --> S[Sensor models<br/>from datasheets]
    A[Actuators<br/>rods · wheels] --> D
  end
  subgraph FSW["Flight software"]
    P[Python reference]
    C[C++ port<br/>separate process]
  end
  S -- "ICD messages (bytes)" --> FSW
  FSW -- "commands" --> A
  FSW -- "CCSDS packets" --> G[Ground segment<br/>archive · trending · drills]
  P <-. "back-to-back gate, 1e-9" .-> C
  Truth --> AN[Analyses<br/>Monte Carlo · linear · budgets · sizing · lifetime]
'''



def _mid_sentence(text: str) -> str:
    """Lower-case the first word for use inside a sentence, unless it is an acronym (ADCS, GNC)."""
    first = text.split(' ', 1)[0]
    return text if first.isupper() else text[0].lower() + text[1:]

def build(hosted: bool = False):
    head()
    ui.dark_mode(True)
    ev = evidence()
    with ui.header().classes('ngc-header items-center no-wrap gap-3 q-px-lg'):
        ui.html('<span class="ngc-brand">Spacecraft<span class="dot">NGC</span></span>', sanitize=False)
        ui.space()
        ui.button('Open the workspace', icon='rocket_launch', on_click=lambda: ui.navigate.to('/app')).props(
            'flat no-caps')
    with ui.column().classes('w-full items-center q-pa-lg gap-8').style('max-width: 1280px; margin: 0 auto'):
        # --- hero -------------------------------------------------------------------------
        with ui.row().classes('w-full no-wrap items-center gap-8').style('min-height: 420px; flex-wrap: wrap'):
            with ui.column().classes('gap-4').style('flex: 1 1 460px'):
                ui.label('RefSat-6 · 6U Earth-imaging CubeSat').classes('tour-num')
                ui.label('Guidance, navigation and control, end to end.').classes('hero-title')
                ui.label('A spacecraft attitude simulator with flight software in Python and C++, a ground segment, '
                         f'and {ev.topics} lessons built into every control.  It is made to teach the job of a GNC '
                         'engineer, and to show it.').classes('hero-sub')
                with ui.row().classes('gap-2 q-mt-sm'):
                    ui.button('Take the 8-minute tour', icon='play_arrow',
                              on_click=lambda: ui.navigate.to(f'/app?tour={TOURS[0].key}')).props(
                        'unelevated no-caps color=primary size=lg')
                    ui.button('Open the workspace', on_click=lambda: ui.navigate.to('/app')).props(
                        'outline no-caps size=lg')
                ui.label('Rest the pointer on anything in the app to learn what it is.  Ctrl+K finds anything.').classes(
                    'text-xs faint')
            with ui.column().style('flex: 1 1 420px; min-width: 340px'):
                s = Session(hosted)
                s.ws.apply_scenario('RefSat-6 mission: one imaging pass')
                Scene3D(s, height=380)
        # --- tours ----------------------------------------------------------------------------
        with ui.column().classes('w-full gap-3'):
            ui.label('Three guided tours').classes('section-title')
            with ui.row().classes('w-full gap-4 items-stretch').style('flex-wrap: wrap'):
                for i, t in enumerate(TOURS):
                    go = (lambda k=t.key: ui.navigate.to(f'/app?tour={k}'))
                    card = ui.column().classes('tour-card gap-2').style('flex: 1 1 300px').props(
                        f'tabindex=0 role=link data-tour="tour-card-{t.key}" aria-label="Start the tour: {t.title}"')
                    card.on('click', go).on('keydown.enter', go)
                    with card:
                        ui.label(f'TOUR {i + 1} · {t.minutes} MIN').classes('tour-num')
                        ui.label(t.title).classes('card-title').style('font-size:19px')
                        ui.label(t.tagline).classes('card-sub').style('font-size:14px')
                        ui.label(f'You are the {_mid_sentence(t.role)}.').classes('text-xs faint')
                        ui.html('<ul style="margin:6px 0 0 18px; padding:0; font-size:13px; line-height:1.7">'
                                + ''.join(f'<li>{html.escape(x)}</li>' for x in t.shows) + '</ul>', sanitize=False)
                        ui.space()
                        ui.button('Start', icon='arrow_forward').props('flat no-caps color=primary')
        # --- evidence -----------------------------------------------------------------------------
        with ui.column().classes('w-full gap-3'):
            ui.label('Evidence').classes('section-title')
            with ui.row().classes('w-full gap-3').style('flex-wrap: wrap'):
                tiles = (
                    (f'{ev.passed}/{len(ev.rows)}', 'requirements verified', 'shell.home' if not ev.generated else '',
                     f'last run {ev.generated[:10]}' if ev.generated else 'run the matrix to fill this'),
                    (str(ev.unit_tests), 'Python unit tests', '', 'one module at a time'),
                    (str(ev.cpp_tests), 'C++ GoogleTests', '', 'flight software port'),
                    (str(ev.b2b_cases), 'back-to-back cases', '', 'Python and C++ agree within 1e-9'),
                    (str(ev.topics), 'lessons', '', f'{ev.questions} quiz questions'),
                    (str(ev.scenarios), 'scenarios', '', f'{ev.analyses} analyses, {ev.faults} fault types'),
                )
                for big, what, _, note in tiles:
                    with ui.column().classes('ngc-card q-pa-md gap-0').style('flex: 1 1 170px'):
                        ui.label(big).classes('evidence-num')
                        ui.label(what).classes('text-sm')
                        ui.label(note).classes('text-xs faint')
            with ui.expansion('The requirements and how each was verified', icon='fact_check').classes(
                    'w-full ngc-card').props('dense'):
                rows = [dict(id=r['id'], text=r['text'], method=r['method'],
                             status={'PASS': '✓ pass', 'FAIL': '■ fail'}.get(r['status'], r['status']),
                             measured=r['measured']) for r in ev.rows]
                t = ui.table(rows=rows, columns=[
                    dict(name='id', label='ID', field='id', align='left'),
                    dict(name='text', label='Requirement', field='text', align='left', style='white-space:normal'),
                    dict(name='method', label='Method', field='method', align='left'),
                    dict(name='status', label='Status', field='status', align='left'),
                    dict(name='measured', label='Measured', field='measured', align='left',
                         style='white-space:normal')], row_key='id', pagination=0).props('dense flat wrap-cells')
                t.classes('w-full')
                t.add_slot('body-cell-status', '''<q-td :props="props"><span :class="props.value.startsWith('✓')
                    ? 'req-pass' : 'req-wait'">{{ props.value }}</span></q-td>''')
        # --- architecture ---------------------------------------------------------------------------
        with ui.column().classes('w-full gap-3'):
            ui.label('How it fits together').classes('section-title')
            with ui.element('div').classes('ngc-card q-pa-md w-full'):
                ui.mermaid(ARCHITECTURE, config={'theme': 'dark'}).classes('w-full')
                ui.label('The flight software sees only what crosses the interface control document (ICD): sensor '
                         'frames in, actuator commands out, as bytes.  The same messages drive the Python reference '
                         'and the C++ port, which is what lets a test gate hold them equal.').classes('card-sub q-mt-sm')
        ui.label('SpacecraftNGC · an educational simulator; not flight software.').classes('text-xs faint q-pb-lg')
