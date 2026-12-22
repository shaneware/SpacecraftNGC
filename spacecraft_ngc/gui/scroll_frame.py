"""A vertically scrolling container: put widgets in `.inner`."""

import tkinter as tk
from tkinter import ttk

BG = '#1e1e2e'


class ScrollFrame(ttk.Frame):
    def __init__(self, parent, **kwargs):
        super().__init__(parent, **kwargs)
        canvas = tk.Canvas(self, bg=BG, highlightthickness=0, borderwidth=0)
        bar = ttk.Scrollbar(self, orient='vertical', command=canvas.yview)
        self.inner = ttk.Frame(canvas)
        window = canvas.create_window((0, 0), window=self.inner, anchor='nw')
        self.inner.bind('<Configure>', lambda e: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda e: canvas.itemconfigure(window, width=e.width))
        canvas.configure(yscrollcommand=bar.set)
        canvas.pack(side='left', fill='both', expand=True)
        bar.pack(side='right', fill='y')

        def wheel(e):
            canvas.yview_scroll(int(-e.delta / 120), 'units')
        self.inner.bind('<Enter>', lambda e: canvas.bind_all('<MouseWheel>', wheel))
        self.inner.bind('<Leave>', lambda e: canvas.unbind_all('<MouseWheel>'))
