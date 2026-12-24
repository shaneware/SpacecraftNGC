"""
Grid of labelled inputs generated from a dataclass declared with `params.param`.
Control laws, estimators, sensors and analyses get their GUI fields from this,
so a new gain, error term or dispersion parameter needs no GUI code.

  bool field          → checkbox
  field with choices  → drop-down
  tuple field         → text entry "x, y, z"
  anything else       → text entry (parsed back to the field's type)
"""

import tkinter as tk
from dataclasses import replace
from tkinter import ttk

from ..params import tunable_fields


def _is(f, t):
    return f.type in (t, t.__name__)


class ParamForm:
    """Rows of (label, input) in `parent`'s grid, starting at `row`.

    `source` is a dataclass or an instance.  Built from an instance, the form
    starts from its values and `value()` returns a copy with the edits applied,
    so fields without `param` (name, product, mount, …) are kept.  Fields named in
    `skip` get no input and keep their default (or the instance's value).
    """

    def __init__(self, parent, source, row: int, skip=()):
        self._cls = source if isinstance(source, type) else type(source)
        self._obj = None if isinstance(source, type) else source
        self._vars = {}
        for f in tunable_fields(self._cls):
            if f.name in skip:
                continue
            ttk.Label(parent, text=f.metadata['label']).grid(row=row, column=0, sticky='w', pady=1)
            current = getattr(self._obj, f.name) if self._obj is not None else f.default
            if _is(f, bool):
                var = tk.BooleanVar(value=current)
                ttk.Checkbutton(parent, variable=var).grid(row=row, column=1, sticky='w', padx=4)
            elif f.metadata.get('choices'):
                var = tk.StringVar(value=current)
                ttk.Combobox(parent, textvariable=var, values=list(f.metadata['choices']),
                             state='readonly', width=9).grid(row=row, column=1, sticky='ew', padx=4)
            else:
                var = tk.StringVar(value=self._text(f, current))
                ttk.Entry(parent, textvariable=var, width=10).grid(row=row, column=1, sticky='ew', padx=4)
            self._vars[f.name] = (f, var)
            row += 1
            if f.metadata['hint']:
                ttk.Label(parent, text=f.metadata['hint'], font=('Helvetica', 7)).grid(
                    row=row, column=0, columnspan=2, sticky='w')
                row += 1
        self.next_row = row

    @staticmethod
    def _text(f, v):
        if _is(f, tuple):
            return ', '.join(f'{float(x):g}' for x in v)
        return str(float(v)) if _is(f, float) else str(v)

    def load(self, obj):
        """Show the values of `obj` (an instance of this form's dataclass)."""
        for name, (f, var) in self._vars.items():
            v = getattr(obj, name)
            var.set(v if _is(f, bool) or f.metadata.get('choices') else self._text(f, v))
        if self._obj is not None:
            self._obj = obj

    def value(self):
        """The dataclass built from the inputs (ValueError on bad input)."""
        kwargs = {}
        for name, (f, var) in self._vars.items():
            v = var.get()
            kwargs[name] = (bool(v) if _is(f, bool) else
                            tuple(float(x) for x in v.replace(',', ' ').split()) if _is(f, tuple) else
                            int(float(v)) if _is(f, int) else
                            float(v) if _is(f, float) else v)
        return replace(self._obj, **kwargs) if self._obj is not None else self._cls(**kwargs)
