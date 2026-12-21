"""
User-tunable parameters declared once, on the dataclass that consumes them.

A control law or analysis declares each tunable field with `param(...)`; the GUI
(`gui/param_form.py`) renders a labelled entry for every such field and builds the
dataclass back from what the user typed.  Adding a parameter is one line.
"""

from dataclasses import field, fields


def param(default, label: str, hint: str = None):
    """A dataclass field carrying its GUI label and an optional hint line."""
    return field(default=default, metadata={'label': label, 'hint': hint})


def tunable_fields(cls_or_obj):
    """The fields declared with `param`, in declaration order."""
    return [f for f in fields(cls_or_obj) if 'label' in f.metadata]
