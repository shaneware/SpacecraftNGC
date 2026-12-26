"""
What every chart card is made of: a `Chart` (one Plotly figure, its title, its learn key) and
the helpers the figure builders share.

Builders are pure functions of a result and a theme, so they run without a browser (tests)
and the page decides only where cards go.  Time-series charts share one x axis in minutes;
the page links their crosshairs and the playback cursor across cards.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import plotly.graph_objects as go

from .. import theme as T

MAX_POINTS = 2500          # per trace: enough for any screen, small enough to stay smooth


@dataclass
class Chart:
    key: str                      # stable id: the card's DOM id and its learn key
    title: str
    fig: go.Figure | None
    learn: str = ''               # hint registry key ('' = the chart key)
    subtitle: str = ''            # one line under the title: what to look for
    timeseries: bool = True       # x is time in minutes: linked crosshair and cursor
    height: int = 260
    empty: str = ''               # shown instead of the figure when there is nothing to draw
    stats: list = field(default_factory=list)   # (label, value) chips under the title


def empty(key: str, title: str, message: str, learn: str = '') -> Chart:
    return Chart(key, title, None, learn=learn, empty=message, timeseries=False, height=120)


def figure(theme: str, ytitle: str = '', height: int = 260, log: bool = False, xtitle: str = 'Time (min)',
           **layout) -> go.Figure:
    fig = go.Figure()
    fig.update_layout(template=f'ngc_{theme}', height=height,
                      xaxis_title=xtitle, yaxis_title=ytitle, **layout)
    if log:
        fig.update_yaxes(type='log', exponentformat='power')
    return fig


def minutes(t) -> np.ndarray:
    return np.asarray(t, float) / 60.0


def decimate(x: np.ndarray, *ys: np.ndarray, n: int = MAX_POINTS):
    """Thin long series to about `n` points, keeping each bucket's extremes (so spikes survive)."""
    x = np.asarray(x)
    if len(x) <= n:
        return (x, *ys)
    buckets = n // 2
    edges = np.linspace(0, len(x), buckets + 1).astype(int)
    keep = set()
    for y in ys:
        y = np.asarray(y, float)
        for a, b in zip(edges[:-1], edges[1:]):
            if b <= a:
                continue
            seg = y[a:b]
            if np.all(np.isnan(seg)):
                keep.add(a)
                continue
            keep.add(a + int(np.nanargmin(seg)))
            keep.add(a + int(np.nanargmax(seg)))
    idx = np.array(sorted(keep))
    return (x[idx], *(np.asarray(y)[idx] for y in ys))


def line(fig, t, y, name, color, width=1.6, dash=None, showlegend=True, **kw):
    tx, ty = decimate(t, y)
    fig.add_trace(go.Scatter(x=tx, y=ty, name=name, mode='lines', showlegend=showlegend,
                             line=dict(color=color, width=width, dash=dash), **kw))


def step(fig, t, y, name, color, width=1.4, **kw):
    tx, ty = decimate(t, y)
    fig.add_trace(go.Scatter(x=tx, y=ty, name=name, mode='lines', line=dict(color=color, width=width, shape='hv'),
                             **kw))


def band(fig, t, lo, hi, name, color, opacity=0.18):
    """A shaded region between lo and hi (drawn first, behind the lines)."""
    tx, tlo, thi = decimate(t, lo, hi)
    fig.add_trace(go.Scatter(x=tx, y=thi, mode='lines', line=dict(width=0), hoverinfo='skip', showlegend=False))
    fig.add_trace(go.Scatter(x=tx, y=tlo, mode='lines', line=dict(width=0), fill='tonexty', name=name,
                             fillcolor=_alpha(color, opacity), hoverinfo='skip'))


def threshold(fig, y, label, color, dash='dot'):
    if fig.layout.yaxis.type == 'log':        # shapes on a log axis are placed in log10 units
        if not y > 0:
            return
        y = float(np.log10(y))
    fig.add_hline(y=y, line=dict(color=color, width=1, dash=dash),
                  annotation=dict(text=label, font=dict(size=10, color=color), xanchor='left', x=0.005,
                                  yanchor='bottom'), annotation_position='top left')


def spans(fig, t, mask, color, name=None, opacity=0.14):
    """Shade the time spans where `mask` is true (eclipse, contact, holdover…)."""
    mask = np.asarray(mask, bool)
    if not mask.any():
        return
    t = np.asarray(t, float)
    edges = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
    for a, b in zip(edges[::2], edges[1::2]):
        fig.add_vrect(x0=t[a], x1=t[min(b, len(t) - 1)], fillcolor=color, opacity=opacity, line_width=0, layer='below')
    if name:                                   # a legend entry for the shading
        fig.add_trace(go.Scatter(x=[None], y=[None], mode='markers', name=name,
                                 marker=dict(size=10, symbol='square', color=_alpha(color, 0.5))))


def _alpha(color: str, a: float) -> str:
    c = color.lstrip('#')[:6]
    r, g, b = (int(c[i:i + 2], 16) for i in (0, 2, 4))
    return f'rgba({r},{g},{b},{a})'


def tokens(theme: str) -> dict:
    return T.TOKENS[theme]


def series(theme: str) -> tuple:
    return T.SERIES[theme]
