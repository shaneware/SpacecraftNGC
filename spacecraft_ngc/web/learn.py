"""
The learn drawer: the full lessons, opened beside the work so the chart that raised the
question stays in view.  A hint's "Learn more" opens its topic at the right section; the
index groups the 58 topics into a curriculum; each topic ends with its quiz.
"""

from __future__ import annotations

import html
import re

from nicegui import ui

from ..education import (anomaly_topics, campaign_topics, control_topics, cpp_topics, design_topics,
                         estimation_topics, imaging_topics, mission_topics, navigation_topics, operations_topics,
                         sensor_topics, telemetry_topics)
from ..education.content import TOPICS
from ..education.quizzes import QUIZZES
from .forms import tour

_FOUNDATIONS = [k for k in TOPICS if not any(k in getattr(m, n) for m, n in (
    (sensor_topics, 'SENSOR_TOPICS'), (mission_topics, 'MISSION_TOPICS'), (estimation_topics, 'ESTIMATION_TOPICS'),
    (cpp_topics, 'CPP_TOPICS'), (operations_topics, 'OPERATIONS_TOPICS'), (control_topics, 'CONTROL_TOPICS'),
    (imaging_topics, 'IMAGING_TOPICS'), (campaign_topics, 'CAMPAIGN_TOPICS'), (design_topics, 'DESIGN_TOPICS'),
    (telemetry_topics, 'TELEMETRY_TOPICS'), (anomaly_topics, 'ANOMALY_TOPICS'),
    (navigation_topics, 'NAVIGATION_TOPICS')))]
CURRICULUM = (
    ('Foundations', _FOUNDATIONS),
    ('Sensors and estimation', [*sensor_topics.SENSOR_TOPICS, *estimation_topics.ESTIMATION_TOPICS]),
    ('Control design', [*control_topics.CONTROL_TOPICS, *design_topics.DESIGN_TOPICS]),
    ('Modes, guidance and FDIR', list(operations_topics.OPERATIONS_TOPICS)),
    ('Imaging and pointing', list(imaging_topics.IMAGING_TOPICS)),
    ('Navigation and time', list(navigation_topics.NAVIGATION_TOPICS)),
    ('Mission and environment', list(mission_topics.MISSION_TOPICS)),
    ('Campaigns and calibration', list(campaign_topics.CAMPAIGN_TOPICS)),
    ('Telemetry and the ground', list(telemetry_topics.TELEMETRY_TOPICS)),
    ('Anomalies and lifetime', list(anomaly_topics.ANOMALY_TOPICS)),
    ('C++ flight software', list(cpp_topics.CPP_TOPICS)),
)


def _slug(text: str) -> str:
    return 'sec-' + re.sub(r'[^a-z0-9]+', '-', text.lower()).strip('-')[:40]


def _paragraphs(body: str) -> str:
    out = []
    for para in re.split(r'\n\s*\n', body.strip()):
        out.append(f'<p style="white-space:pre-wrap">{html.escape(para)}</p>')
    return ''.join(out)


class LearnDrawer:
    def __init__(self, session):
        self.s = session
        self.topic = None
        self.query = ''
        self.quiz_i = 0
        self.score: dict = {}                  # topic -> set of question indexes answered right
        self.drawer = ui.right_drawer(value=False, fixed=True, bordered=True).props(
            'width=700 overlay behavior=desktop').classes('learn-drawer q-pa-none')
        tour(self.drawer, 'learn-drawer')
        self.drawer.on_value_change(lambda e: self._opened(e.value))
        with self.drawer:
            self.body = ui.column().classes('w-full q-pa-lg gap-2')
        self.render()

    def _opened(self, v):
        self.s.learn_open = bool(v)
        self.s.emit('view')

    def open(self, topic: str | None = None, section: str = ''):
        if topic and topic in TOPICS:
            if topic != self.topic:
                self.quiz_i = 0
            self.topic = topic
        self.render()
        self.drawer.value = True
        self.s.learn_open = True
        if section and self.topic:
            heading = next((x['heading'] for x in TOPICS[self.topic]['sections'] if x['heading'].startswith(section)), '')
            if heading:
                sid = _slug(heading)
                ui.run_javascript(f'''setTimeout(() => {{ const h = document.getElementById("{sid}");
                    if (h) {{ h.scrollIntoView({{block: "start", behavior: ngc.reduceMotion ? "auto" : "smooth"}});
                    h.classList.add("flash"); setTimeout(() => h.classList.remove("flash"), 1700); }} }}, 250);''')

    def close(self):
        self.drawer.value = False

    def toggle(self):
        if self.drawer.value:
            self.close()
        else:
            self.open()

    def render(self):
        self.body.clear()
        with self.body:
            with ui.row().classes('w-full items-center no-wrap'):
                if self.topic:
                    ui.button(icon='arrow_back', on_click=self._index).props('flat round dense aria-label="All lessons"')
                ui.label('Learn').classes('section-title').style('margin:0')
                ui.space()
                ui.button(icon='close', on_click=self.close).props('flat round dense aria-label="Close lessons"')
            if self.topic is None:
                self._render_index()
            else:
                self._render_topic(self.topic)

    def _index(self):
        self.topic = None
        self.render()

    def _render_index(self):
        ui.label('Lessons').classes('hero-title').style('font-size:28px')
        ui.label(f'{len(TOPICS)} topics and {sum(len(q) for q in QUIZZES.values())} quiz questions.  Every control '
                 'and chart in the app links to one of these: rest the pointer on it, then "Learn more".').classes('muted')
        q = ui.input(placeholder='Search lessons…', value=self.query).props('dense outlined clearable').classes('w-full')
        q.on('update:model-value', lambda e: self._search(e.args))
        self.list = ui.column().classes('w-full gap-1')
        self._render_list()

    def _search(self, v):
        self.query = (v or '').strip().lower()
        self._render_list()

    def _render_list(self):
        self.list.clear()
        with self.list:
            for group, keys in CURRICULUM:
                keys = [k for k in keys if k in TOPICS and (not self.query or self.query in TOPICS[k]['title'].lower()
                                                            or any(self.query in x['heading'].lower() or
                                                                   self.query in x['body'].lower()
                                                                   for x in TOPICS[k]['sections']))]
                if not keys:
                    continue
                ui.label(group).classes('section-title')
                for k in keys:
                    t = TOPICS[k]
                    n = len(QUIZZES.get(k, []))
                    done = len(self.score.get(k, ()))
                    with ui.row().classes('w-full items-center no-wrap rail-like q-px-sm q-py-xs cursor-pointer').on(
                            'click', lambda k=k: self.open(k)).style('border-radius:8px'):
                        ui.label(t.get('icon', '•')).style('width:22px')
                        ui.label(t['title']).classes('text-sm')
                        ui.space()
                        if n:
                            ui.label(f'{done}/{n}' if done else f'{n} Q').classes('text-xs faint')

    def _render_topic(self, key):
        t = TOPICS[key]
        with ui.column().classes('w-full gap-0 learn-body'):
            ui.label(f'{t.get("icon", "")}  {t["title"]}').classes('hero-title').style('font-size:26px; margin-bottom:6px')
            with ui.row().classes('gap-1 q-mb-sm'):
                for x in t['sections']:
                    ui.button(x['heading'], on_click=lambda h=x['heading']: self.open(key, h)).props(
                        'flat dense no-caps size=sm').classes('text-xs')
            for x in t['sections']:
                ui.html(f'<h3 id="{_slug(x["heading"])}">{html.escape(x["heading"])}</h3>', sanitize=False)
                ui.html(_paragraphs(x['body']), sanitize=False)
                if x.get('key_points'):
                    ui.html('<ul class="learn-keys">' + ''.join(f'<li>{html.escape(p)}</li>' for p in x['key_points'])
                            + '</ul>', sanitize=False)
            if t.get('worked_example'):
                ui.html('<h3 id="sec-worked-example">Worked example</h3>', sanitize=False)
                ui.html(f'<div class="learn-example mono">{html.escape(t["worked_example"])}</div>', sanitize=False)
            if QUIZZES.get(key):
                ui.html('<h3 id="sec-quiz">Check your understanding</h3>', sanitize=False)
                self.quiz = ui.column().classes('w-full gap-2')
                self._render_question(key)

    def _render_question(self, key, chosen: int | None = None):
        qs = QUIZZES[key]
        self.quiz.clear()
        with self.quiz:
            if self.quiz_i >= len(qs):
                right = len(self.score.get(key, ()))
                ui.label(f'Done: {right} of {len(qs)} right first time.').classes('card-title')
                ui.button('Start again', on_click=lambda: self._restart(key)).props('flat no-caps')
                return
            q = qs[self.quiz_i]
            ui.label(f'Question {self.quiz_i + 1} of {len(qs)} · {q.get("difficulty", "")}').classes('text-xs faint')
            ui.label(q['text']).classes('text-sm').style('font-weight:600; line-height:1.5')
            for i, opt in enumerate(q['options']):
                cls = 'quiz-opt text-sm'
                if chosen is not None:
                    cls += ' right' if i == q['answer'] else (' wrong' if i == chosen else '')
                el = ui.label(opt).classes(cls).props('tabindex=0 role=button')
                if chosen is None:
                    el.on('click', lambda i=i: self._answer(key, i))
                    el.on('keydown.enter', lambda i=i: self._answer(key, i))
            if chosen is not None:
                ok = chosen == q['answer']
                ui.label(('✓ Right.  ' if ok else '■ Not quite.  ') + q['explanation']).classes('text-sm').style(
                    f'color: var(--{"status-good" if ok else "text"}); line-height:1.55')
                ui.button('Next question', icon='arrow_forward', on_click=lambda: self._next(key)).props(
                    'unelevated no-caps color=primary')

    def _answer(self, key, i):
        if i == QUIZZES[key][self.quiz_i]['answer']:
            self.score.setdefault(key, set()).add(self.quiz_i)
        self._render_question(key, i)

    def _next(self, key):
        self.quiz_i += 1
        self._render_question(key)

    def _restart(self, key):
        self.quiz_i = 0
        self.score.pop(key, None)
        self._render_question(key)
