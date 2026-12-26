"""
What the home page can claim, and the proof behind each claim.

Requirement results come from the last verification run
(`python -m spacecraft_ngc.verification --json spacecraft_ngc/web/evidence.json`); test counts
are read from the test sources, so they cannot go stale.
"""

from __future__ import annotations

import ast
import json
import re
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = ROOT / 'spacecraft_ngc' / 'web' / 'evidence.json'


@dataclass(frozen=True)
class Evidence:
    rows: list = field(default_factory=list)      # one dict per requirement
    generated: str = ''                           # when the matrix was run ('' = never)
    unit_tests: int = 0
    cpp_tests: int = 0
    b2b_cases: int = 0
    topics: int = 0
    questions: int = 0
    scenarios: int = 0
    analyses: int = 0
    faults: int = 0

    @property
    def passed(self) -> int:
        return sum(r['status'] == 'PASS' for r in self.rows)

    @property
    def checked(self) -> int:
        return sum(r['status'] in ('PASS', 'FAIL') for r in self.rows)


def _count_unit_tests() -> int:
    n = 0
    for p in (ROOT / 'tests').glob('test_*.py'):
        for node in ast.walk(ast.parse(p.read_text(encoding='utf-8'))):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name.startswith('test'):
                n += 1
    return n


def _count_cpp_tests() -> int:
    pattern = re.compile(r'^\s*TEST(_F|_P)?\s*\(', re.M)
    return sum(len(pattern.findall(p.read_text(encoding='utf-8'))) for p in (ROOT / 'fsw_cpp' / 'tests').glob('*.cpp'))


def _count_b2b() -> int:
    try:
        from ..fsw.back_to_back import cases
        return len(list(cases()))
    except Exception:
        return 0


def _rows() -> tuple[list, str]:
    try:
        data = json.loads(EVIDENCE.read_text(encoding='utf-8'))
        return data['rows'], data.get('generated', '')
    except (OSError, ValueError, KeyError):
        from ..verification import REQUIREMENTS
        return [dict(id=r.id, text=r.text, parent=r.parent or '', method=r.method,
                     status='not run' if r.check else f'Phase {r.phase}', measured='', detail='', seconds=0)
                for r in REQUIREMENTS], ''


@lru_cache(maxsize=1)
def evidence() -> Evidence:
    from ..analysis import ANALYSES
    from ..education.content import TOPICS
    from ..education.quizzes import QUIZZES
    from ..faults import FAULT_TYPES
    from ..scenarios import SCENARIOS
    rows, generated = _rows()
    return Evidence(rows=rows, generated=generated, unit_tests=_count_unit_tests(), cpp_tests=_count_cpp_tests(),
                    b2b_cases=_count_b2b(), topics=len(TOPICS), questions=sum(len(q) for q in QUIZZES.values()),
                    scenarios=len(SCENARIOS), analyses=len(ANALYSES), faults=len(FAULT_TYPES))
