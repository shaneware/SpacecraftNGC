"""
Grid of labelled entries generated from a dataclass declared with `params.param`.
Control laws and analyses get their GUI fields from this, so a new gain or
dispersion parameter needs no GUI code.
"""

import tkinter as tk
from tkinter import ttk

from ..params import tunable_fields


class ParamForm:
    """Rows of (label, entry) in `parent`'s grid, starting at `row`."""

    def __init__(self, parent, cls, row: int):
        self._cls = cls
        self._vars = {}
        for f in tunable_fields(cls):
            ttk.Label(parent, text=f.metadata['label']).grid(row=row, column=0, sticky='w', pady=1)
            var = tk.StringVar(value=str(float(f.default) if f.type in (float, 'float') else f.default))
            ttk.Entry(parent, textvariable=var, width=10).grid(row=row, column=1, sticky='ew', padx=4)
            self._vars[f.name] = (f, var)
            row += 1
            if f.metadata['hint']:
                ttk.Label(parent, text=f.metadata['hint'], font=('Helvetica', 7)).grid(
                    row=row, column=0, columnspan=2, sticky='w')
                row += 1
        self.next_row = row

    def value(self):
        """The dataclass built from what the user typed (ValueError on bad input)."""
        kwargs = {}
        for name, (f, var) in self._vars.items():
            text = var.get()
            kwargs[name] = (int(float(text)) if f.type in (int, 'int') else
                            float(text) if f.type in (float, 'float') else text)
        return self._cls(**kwargs)
