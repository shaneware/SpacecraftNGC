"""
Education and quiz panel — right side of the main window.
"""

import tkinter as tk
from tkinter import ttk
import textwrap

from ..education.content import get_topic_list, get_topic
from ..education.quizzes  import get_quiz_for_topic, check_answer

BG    = '#1e1e2e'
BG2   = '#2a2a3e'
ACCENT= '#89b4fa'
TEXT  = '#cdd6f4'
GREEN = '#a6e3a1'
RED   = '#f38ba8'
YELLOW= '#f9e2af'
SUBTEXT='#6c7086'


class EducationPanel(ttk.Frame):
    """
    Right-side panel with two sub-tabs:
      • Learn   — topic selector + explanation text + worked example
      • Quiz    — interactive multiple-choice quiz per topic
    """

    def __init__(self, parent, **kwargs):
        super().__init__(parent, **kwargs)
        self._current_topic = None
        self._quiz_questions = []
        self._quiz_idx       = 0
        self._score          = 0
        self._answered       = False
        self._build_ui()

    # ------------------------------------------------------------------
    # UI construction
    # ------------------------------------------------------------------

    def _build_ui(self):
        nb = ttk.Notebook(self)
        nb.pack(fill='both', expand=True)

        self._learn_tab = ttk.Frame(nb, padding=4)
        self._quiz_tab  = ttk.Frame(nb, padding=4)
        nb.add(self._learn_tab, text='📖  Learn')
        nb.add(self._quiz_tab,  text='🎯  Quiz')

        self._build_learn_tab()
        self._build_quiz_tab()

        # Load default topic now that all widgets exist
        if getattr(self, '_pending_default_topic', None):
            self._load_topic(self._pending_default_topic)

    # ------------------------------------------------------------------
    # Learn tab
    # ------------------------------------------------------------------

    def _build_learn_tab(self):
        f = self._learn_tab

        ttk.Label(f, text="Select Topic:", font=('Helvetica', 10, 'bold')).pack(
            fill='x', pady=(0, 4))

        # Topic listbox
        topic_frame = ttk.Frame(f)
        topic_frame.pack(fill='x', pady=(0, 6))

        topics = get_topic_list()
        self._topic_lb = tk.Listbox(
            topic_frame, height=7, selectmode='single',
            bg=BG2, fg=TEXT, selectbackground=ACCENT,
            font=('Helvetica', 9)
        )
        for key, icon, title in topics:
            self._topic_lb.insert('end', f"  {icon}  {title}")
        self._topic_lb.pack(fill='x')
        self._topic_lb.bind('<<ListboxSelect>>', self._on_topic_select)

        ttk.Separator(f, orient='horizontal').pack(fill='x', pady=4)

        # Content area
        content_frame = ttk.Frame(f)
        content_frame.pack(fill='both', expand=True)

        scroll = ttk.Scrollbar(content_frame)
        scroll.pack(side='right', fill='y')

        self._content_text = tk.Text(
            content_frame, wrap='word', yscrollcommand=scroll.set,
            bg=BG2, fg=TEXT, font=('Helvetica', 9),
            relief='flat', state='disabled',
            padx=8, pady=8
        )
        self._content_text.pack(fill='both', expand=True)
        scroll.config(command=self._content_text.yview)

        # Configure text tags for formatting
        self._content_text.tag_config('title',    font=('Helvetica', 12, 'bold'),
                                       foreground=ACCENT)
        self._content_text.tag_config('heading',  font=('Helvetica', 10, 'bold'),
                                       foreground=YELLOW)
        self._content_text.tag_config('body',     font=('Helvetica', 9),
                                       foreground=TEXT)
        self._content_text.tag_config('bullet',   font=('Helvetica', 9),
                                       foreground=GREEN)
        self._content_text.tag_config('example',  font=('Courier', 8),
                                       foreground='#94e2d5', background='#1a1a2e',
                                       relief='groove')
        self._content_text.tag_config('subtext',  font=('Helvetica', 8, 'italic'),
                                       foreground=SUBTEXT)

        # First topic will be loaded after both tabs are built (see _build_ui)
        self._pending_default_topic = topics[0][0] if topics else None
        if topics:
            self._topic_lb.selection_set(0)

    def _on_topic_select(self, event):
        sel = self._topic_lb.curselection()
        if not sel:
            return
        key = get_topic_list()[sel[0]][0]
        self._load_topic(key)

    def _load_topic(self, topic_key: str):
        self._current_topic = topic_key
        topic = get_topic(topic_key)
        if not topic:
            return

        txt = self._content_text
        txt.config(state='normal')
        txt.delete('1.0', 'end')

        # Title
        txt.insert('end', f"\n{topic['icon']}  {topic['title']}\n\n", 'title')

        # Sections
        for section in topic.get('sections', []):
            txt.insert('end', f"{section['heading']}\n", 'heading')
            txt.insert('end', f"{section['body']}\n\n", 'body')

            if section.get('key_points'):
                txt.insert('end', "Key Points:\n", 'heading')
                for pt in section['key_points']:
                    txt.insert('end', f"  ✦ {pt}\n", 'bullet')
                txt.insert('end', '\n')

        # Worked example
        if topic.get('worked_example'):
            txt.insert('end', '\n─── Worked Example ───\n', 'heading')
            txt.insert('end', '\n' + topic['worked_example'] + '\n\n', 'example')

        txt.config(state='disabled')
        txt.see('1.0')

        # Sync quiz to this topic
        self._load_quiz_for_topic(topic_key)

    # ------------------------------------------------------------------
    # Quiz tab
    # ------------------------------------------------------------------

    def _build_quiz_tab(self):
        f = self._quiz_tab

        # Header row
        hdr = ttk.Frame(f)
        hdr.pack(fill='x', pady=(0, 6))
        self._quiz_topic_label = ttk.Label(hdr, text="Select a topic in 'Learn' to quiz",
                                            font=('Helvetica', 10, 'bold'))
        self._quiz_topic_label.pack(side='left')

        self._score_label = ttk.Label(hdr, text="Score: 0/0", foreground=GREEN)
        self._score_label.pack(side='right', padx=4)

        ttk.Separator(f, orient='horizontal').pack(fill='x', pady=4)

        # Progress
        self._progress_label = ttk.Label(f, text="Question 1 of 1",
                                          foreground=SUBTEXT, font=('Helvetica', 9))
        self._progress_label.pack(fill='x')

        # Question text
        self._q_text = tk.Text(
            f, height=5, wrap='word', bg=BG2, fg=TEXT,
            font=('Helvetica', 10), relief='flat', state='disabled',
            padx=6, pady=6
        )
        self._q_text.pack(fill='x', pady=(4, 8))

        # Answer options (radio buttons)
        self._answer_var = tk.IntVar(value=-1)
        self._option_btns = []
        self._option_frame = ttk.Frame(f)
        self._option_frame.pack(fill='x')
        for i in range(4):
            btn = ttk.Radiobutton(
                self._option_frame, text=f"Option {i}",
                variable=self._answer_var, value=i
            )
            btn.pack(fill='x', pady=2, padx=4)
            self._option_btns.append(btn)

        # Submit / next
        btn_row = ttk.Frame(f)
        btn_row.pack(fill='x', pady=8)

        self._submit_btn = ttk.Button(btn_row, text="Submit Answer",
                                       command=self._submit_answer, width=14)
        self._submit_btn.pack(side='left', padx=4)

        self._next_btn = ttk.Button(btn_row, text="Next →", command=self._next_question,
                                     width=10, state='disabled')
        self._next_btn.pack(side='left', padx=4)

        # Restart on its own row: the quiz column is narrow, and a third button on the row
        # above was pushed past its edge.
        restart_row = ttk.Frame(f)
        restart_row.pack(fill='x', pady=(0, 6))
        self._restart_btn = ttk.Button(restart_row, text="Restart",
                                        command=self._restart_quiz, width=10)
        self._restart_btn.pack(side='left', padx=4)

        # Difficulty badge
        self._diff_label = ttk.Label(f, text="", font=('Helvetica', 8, 'italic'))
        self._diff_label.pack(fill='x', padx=4)

        # Feedback / explanation area
        expl_frame = ttk.LabelFrame(f, text="Explanation")
        expl_frame.pack(fill='both', expand=True, pady=(4, 0))

        scroll = ttk.Scrollbar(expl_frame)
        scroll.pack(side='right', fill='y')

        self._expl_text = tk.Text(
            expl_frame, wrap='word', yscrollcommand=scroll.set,
            bg=BG, fg=TEXT, font=('Helvetica', 9),
            relief='flat', state='disabled', padx=6, pady=6, height=6
        )
        self._expl_text.pack(fill='both', expand=True)
        self._expl_text.tag_config('correct',  foreground=GREEN, font=('Helvetica', 10, 'bold'))
        self._expl_text.tag_config('wrong',    foreground=RED,   font=('Helvetica', 10, 'bold'))
        self._expl_text.tag_config('body',     foreground=TEXT,  font=('Helvetica', 9))
        scroll.config(command=self._expl_text.yview)

    def _load_quiz_for_topic(self, topic_key: str):
        self._quiz_questions = get_quiz_for_topic(topic_key)
        self._quiz_idx  = 0
        self._score     = 0
        self._answered  = False

        topic = get_topic(topic_key)
        title = topic.get('title', topic_key) if topic else topic_key
        self._quiz_topic_label.config(text=f"Quiz: {title}")
        self._score_label.config(text="Score: 0/0")

        if self._quiz_questions:
            self._show_question(0)
        else:
            self._q_text.config(state='normal')
            self._q_text.delete('1.0', 'end')
            self._q_text.insert('end', "No quiz questions yet for this topic.")
            self._q_text.config(state='disabled')

    def _show_question(self, idx: int):
        if not self._quiz_questions or idx >= len(self._quiz_questions):
            return

        q = self._quiz_questions[idx]
        n = len(self._quiz_questions)

        self._progress_label.config(text=f"Question {idx+1} of {n}")
        self._answer_var.set(-1)
        self._answered = False
        self._next_btn.config(state='disabled')
        self._submit_btn.config(state='normal')

        difficulty_colors = {'basic': GREEN, 'intermediate': YELLOW, 'advanced': RED}
        diff = q.get('difficulty', 'basic')
        color = difficulty_colors.get(diff, TEXT)
        self._diff_label.config(text=f"Difficulty: {diff.capitalize()}", foreground=color)

        # Question text
        self._q_text.config(state='normal')
        self._q_text.delete('1.0', 'end')
        self._q_text.insert('end', q['text'])
        self._q_text.config(state='disabled')

        # Options
        for i, (btn, opt) in enumerate(zip(self._option_btns, q['options'])):
            btn.config(text=opt, state='normal', style='TRadiobutton')

        # Clear explanation
        self._expl_text.config(state='normal')
        self._expl_text.delete('1.0', 'end')
        self._expl_text.config(state='disabled')

    def _submit_answer(self):
        if self._answered or not self._quiz_questions:
            return
        selected = self._answer_var.get()
        if selected < 0:
            return   # nothing selected

        q = self._quiz_questions[self._quiz_idx]
        is_correct, explanation = check_answer(q, selected)

        self._answered = True
        if is_correct:
            self._score += 1
        self._score_label.config(
            text=f"Score: {self._score}/{self._quiz_idx + 1}"
        )

        # Highlight correct / wrong in explanation
        self._expl_text.config(state='normal')
        self._expl_text.delete('1.0', 'end')
        if is_correct:
            self._expl_text.insert('end', "✓ Correct!\n\n", 'correct')
        else:
            correct_opt = q['options'][q['answer']]
            self._expl_text.insert('end', f"✗ Incorrect.\n\nCorrect answer: {correct_opt}\n\n",
                                    'wrong')
        self._expl_text.insert('end', explanation, 'body')
        self._expl_text.config(state='disabled')

        # Disable answer buttons, enable next
        for btn in self._option_btns:
            btn.config(state='disabled')
        self._submit_btn.config(state='disabled')
        self._next_btn.config(state='normal')

    def _next_question(self):
        n = len(self._quiz_questions)
        if self._quiz_idx + 1 < n:
            self._quiz_idx += 1
            self._show_question(self._quiz_idx)
        else:
            # Quiz complete
            self._show_quiz_complete()

    def _restart_quiz(self):
        if self._current_topic:
            self._load_quiz_for_topic(self._current_topic)

    def _show_quiz_complete(self):
        n = len(self._quiz_questions)
        pct = 100 * self._score / n if n > 0 else 0
        grade = ("Outstanding" if pct >= 90 else
                 "Solid" if pct >= 70 else
                 "Needs review" if pct >= 50 else "Keep studying!")

        self._q_text.config(state='normal')
        self._q_text.delete('1.0', 'end')
        self._q_text.insert(
            'end',
            f"Quiz Complete!\n\n"
            f"Score: {self._score}/{n} ({pct:.0f}%)\n"
            f"Assessment: {grade}\n\n"
            f"Click 'Restart' to retake, or select a new topic."
        )
        self._q_text.config(state='disabled')
        self._next_btn.config(state='disabled')
        self._submit_btn.config(state='disabled')
        self._score_label.config(
            text=f"Final: {self._score}/{n} ({pct:.0f}%)"
        )

    # ------------------------------------------------------------------
    # External: sync topic from simulation events
    # ------------------------------------------------------------------

    def load_topic_by_key(self, key: str):
        """Load a specific topic (called e.g. when user starts B-dot sim)."""
        topics = get_topic_list()
        for i, (k, _, _) in enumerate(topics):
            if k == key:
                self._topic_lb.selection_clear(0, 'end')
                self._topic_lb.selection_set(i)
                self._topic_lb.see(i)
                self._load_topic(key)
                break
