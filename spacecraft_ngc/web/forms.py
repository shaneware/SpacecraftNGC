"""
Inputs generated from `params.param` declarations, so a new gain, error term or analysis
setting needs no GUI code.  Every input carries its learn key (`field.<Class>.<name>`): rest
the pointer on it and its hint and lesson appear.

    bool              switch
    choices           select
    tuple             one number per element, in a row
    int / float       number (applied on blur or Enter, so typing never fights the model)
    str               text
"""

from __future__ import annotations

from dataclasses import replace
from typing import Callable

from nicegui import ui

from ..app.hints import field_key
from ..params import tunable_fields


def _is(f, t) -> bool:
    return f.type in (t, t.__name__) or (isinstance(f.type, str) and f.type.startswith(t.__name__))


def learn(el, key: str):
    """Mark an element for hover-to-learn."""
    return el.props(f'data-learn="{key}"')


def tour(el, name: str):
    """Mark an element as a tour target."""
    return el.props(f'data-tour="{name}"')


def number(label: str, value, on_change: Callable, *, key: str = '', step=None, fmt: str = None,
           suffix: str = '', min=None, max=None, width: str = 'w-full', dense=True):
    """A number input that commits on blur / Enter (not on every keystroke)."""
    n = ui.number(label, value=value, step=step, format=fmt, min=min, max=max, suffix=suffix or None)
    n.classes(width).props('dense outlined' if dense else 'outlined')

    def commit(_=None):
        v = n.value
        if v is None:
            n.value = value
            return
        on_change(v)
    n.on('blur', commit)
    n.on('keydown.enter', commit)
    if key:
        learn(n, key)
    return n


def vector(label: str, values, on_change: Callable, *, key: str = '', fmt: str = '%.4g', names='xyz',
           scale: float = 1.0):
    """A row of numbers for a tuple field (shown multiplied by `scale`)."""
    vals = [float(v) * scale for v in values]
    with ui.column().classes('w-full gap-0') as col:
        ui.label(label).classes('text-xs muted')
        with ui.row().classes('w-full no-wrap gap-1'):
            boxes = []
            for i, v in enumerate(vals):
                def commit(_=None, i=i):
                    out = [b.value if b.value is not None else vals[j] for j, b in enumerate(boxes)]
                    on_change(tuple(x / scale for x in out))
                b = ui.number(names[i] if i < len(names) else str(i), value=v, format=fmt)
                b.classes('flex-1 min-w-0').props('dense outlined')
                b.on('blur', commit)
                b.on('keydown.enter', commit)
                boxes.append(b)
    if key:
        learn(col, key)
    return col


def param_form(obj, on_change: Callable, skip=(), cls_name: str = None):
    """Inputs for every `param` field of `obj`; `on_change(new_obj)` gets a copy with the edit."""
    cls = type(obj)
    name = cls_name or cls.__name__
    for f in tunable_fields(cls):
        if f.name in skip:
            continue
        label = f.metadata['label']
        hint = (f.metadata.get('hint') or '').strip(' ←')
        key = field_key(cls, f.name)
        current = getattr(obj, f.name)

        def set_(v, f=f):
            on_change(replace(obj, **{f.name: v}))

        if _is(f, bool):
            el = ui.switch(label, value=bool(current), on_change=lambda e, s=set_: s(bool(e.value)))
            el.props('dense').classes('text-sm')
        elif f.metadata.get('choices'):
            choices = f.metadata['choices']        # values, or value -> label
            options = dict(choices) if isinstance(choices, dict) else list(choices)
            values = list(choices)
            el = ui.select(options, label=label, value=current if current in values else values[0],
                           on_change=lambda e, s=set_: s(e.value)).classes('w-full').props('dense outlined options-dense')
        elif _is(f, tuple):
            el = vector(label, current, lambda v, s=set_: s(tuple(v)), names=[str(i + 1) for i in range(len(current))]
                        if len(current) != 3 else 'xyz')
        elif _is(f, int):
            el = number(label, current, lambda v, s=set_: s(int(v)), step=1, fmt='%d')
        elif _is(f, float) or isinstance(current, float):
            el = number(label, current, lambda v, s=set_: s(float(v)), fmt='%.6g')
        else:
            el = ui.input(label, value='' if current is None else str(current))
            el.classes('w-full').props('dense outlined')
            el.on('blur', lambda e, el=el, s=set_: s(el.value))
        learn(el, key)
        if hint and len(hint) <= 70:          # short notes stay inline; the bubble has the rest
            ui.label(hint).classes('field-hint')
