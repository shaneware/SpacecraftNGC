"""
The Drill page: the on-call brief, the diagnosis form, and the graded debrief.

While a drill is open the visualization panel shows only what the ground has (the
Telemetry and Trends pages); submitting the diagnosis grades it here and calls
`on_graded`, which brings the truth pages back so the debrief can be checked
against what really happened.
"""

import tkinter as tk
from tkinter import ttk

from ..ops import drills

TEXT, MUTED = '#cdd6f4', '#9399b2'
_IDLE = ('Run ⚠ Anomaly Drill to fly three orbits of routine operations with a hidden fault.  '
         'While it is open, only received telemetry is shown: the Telemetry and Trends pages.')


class DrillPage:
    def __init__(self, page, on_graded):
        self._on_graded = on_graded
        self._drill = self._result = None
        frame = ttk.Frame(page, padding=8)
        frame.pack(fill='both', expand=True)

        self._brief = ttk.Label(frame, text=_IDLE, wraplength=520, justify='left')
        self._brief.pack(side='top', fill='x', pady=(0, 8))
        # Wrap to the page's width, which the window and the paned dividers set
        self._brief.bind('<Configure>', lambda e: self._brief.config(wraplength=max(200, e.width - 8)))

        form = ttk.LabelFrame(frame, text='Diagnosis', padding=6)
        form.pack(side='top', fill='x')
        self._unit, self._fault, self._onset = tk.StringVar(), tk.StringVar(), tk.StringVar()
        ttk.Label(form, text='Unit').grid(row=0, column=0, sticky='w', padx=(0, 6), pady=2)
        self._unit_box = ttk.Combobox(form, textvariable=self._unit, state='readonly', width=28)
        self._unit_box.grid(row=0, column=1, sticky='w', pady=2)
        ttk.Label(form, text='Fault').grid(row=1, column=0, sticky='w', padx=(0, 6), pady=2)
        self._faults = drills.fault_choices()
        self._fault_box = ttk.Combobox(form, textvariable=self._fault, state='readonly', width=34,
                                       values=[label for _, label in self._faults])
        self._fault_box.grid(row=1, column=1, sticky='w', pady=2)
        ttk.Label(form, text='Onset').grid(row=2, column=0, sticky='w', padx=(0, 6), pady=2)
        ttk.Entry(form, textvariable=self._onset, width=12).grid(row=2, column=1, sticky='w', pady=2)
        ttk.Label(form, text='h:mm:ss (as in the event logs) or minutes (as on the plots)',
                  foreground=MUTED, font=('Helvetica', 8)).grid(row=3, column=1, sticky='w')
        self._submit = ttk.Button(form, text='Submit diagnosis', command=self._grade, state='disabled')
        self._submit.grid(row=4, column=1, sticky='w', pady=(6, 0))
        self._error = ttk.Label(form, text='', foreground='#f38ba8')
        self._error.grid(row=5, column=1, sticky='w')

        self._text = tk.Text(frame, wrap='word', height=14, bg='#181825', fg=TEXT, relief='flat',
                             font=('Consolas', 9), padx=6, pady=4)
        self._text.pack(side='top', fill='both', expand=True, pady=(8, 0))
        self._text.tag_configure('head', foreground='#89b4fa', font=('Consolas', 9, 'bold'))
        self._text.config(state='disabled')

    @property
    def open(self) -> bool:
        """A drill is waiting for its diagnosis."""
        return self._drill is not None and str(self._submit['state']) == 'normal'

    def start(self, drill, result):
        self._drill, self._result = drill, result
        cfg = result.config
        self._unit_box.config(values=drills.unit_choices(len(cfg.wheels.wheels), len(cfg.magnetorquers.rods)))
        for v in (self._unit, self._fault, self._onset):
            v.set('')
        minutes = drill.duration_s / 60.0
        quiet = drill.difficulty != 'Any fault'
        self._brief.config(text=(
            f'Drill #{drill.number}.  You are on call.  RefSat-6 has flown {minutes:.0f} minutes of routine '
            f'imaging operations, and something has gone wrong with one unit, or the bus.'
            + ('  This one is quiet: nothing on board will have tripped.' if quiet else '') +
            '\n\nWork from the Telemetry and Trends pages only: the truth pages come back when you submit.  '
            'Build a timeline, list what changed, and find the one cause that explains every symptom.'))
        self._submit.config(state='normal')
        self._error.config(text='')
        self._write([])

    def clear(self):
        self._drill = self._result = None
        self._brief.config(text=_IDLE)
        self._submit.config(state='disabled')
        self._write([])

    def _grade(self):
        try:
            onset = drills.parse_time(self._onset.get())
        except ValueError as e:
            self._error.config(text=str(e))
            return
        key = dict((label, k) for k, label in self._faults).get(self._fault.get(), '')
        g = drills.grade(self._drill, drills.Answer(self._unit.get(), key, onset), self._result)
        self._error.config(text='')
        self._submit.config(state='disabled')
        self._write(g.debrief)
        self._on_graded(g)

    def debrief(self) -> str:
        return self._text.get('1.0', 'end').strip()

    def _write(self, lines):
        self._text.config(state='normal')
        self._text.delete('1.0', 'end')
        heads = ('What it looked like', 'Timeline', 'What the team would do next')
        for line in lines:
            self._text.insert('end', line + '\n', 'head' if line in heads or line.startswith('Total ') else '')
        self._text.config(state='disabled')
