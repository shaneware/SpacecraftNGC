"""
User-tunable parameters declared once, on the dataclass that consumes them.

A control law, estimator, sensor, fidelity level or analysis declares each
tunable field with `param(...)`; the GUI (`web/forms.py`) renders an input,
switch or select for every such field and builds the dataclass back from
what the user typed.  Adding a parameter is one line.
"""

from dataclasses import field, fields


def param(default, label: str, hint: str = None, choices: tuple | dict = None):
    """A dataclass field carrying its GUI label, an optional hint line, and allowed values.

    choices is a tuple of values, or a dict of value -> the label shown for it.
    """
    return field(default=default, metadata={'label': label, 'hint': hint, 'choices': choices})


def tunable_fields(cls_or_obj):
    """The fields declared with `param`, in declaration order."""
    return [f for f in fields(cls_or_obj) if 'label' in f.metadata]
