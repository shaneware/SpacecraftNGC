"""
The design system: colour, type and spacing tokens, and the Plotly template built from them.

Colours follow one rule set (the dataviz method in docs/design/gui-redesign.md):
  - x, y, z components always take series slots 1–3 (blue, orange, aqua): the only three
    categorical slots that stay distinguishable as a set for every colour-vision type;
  - magnitudes and thresholds use neutral inks, never a fourth hue;
  - status colours (good / warning / serious / critical) are reserved for limits and FDIR,
    and always come with an icon or a word.
Dark is the default (mission control); light is selected, not inverted: every token has its
own value in each theme.
"""

import plotly.graph_objects as go
import plotly.io as pio

SERIES = {
    'dark': ('#338ced', '#e76624', '#00a888', '#d28e05', '#e24d8b', '#0aac23', '#9887ef', '#eb6263'),
    'light': ('#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647'),
}
STATUS = {'good': '#0aac23', 'warning': '#fbb315', 'serious': '#f18a59', 'critical': '#dc3c3d'}

TOKENS = {
    'dark': dict(bg='#0b0f17', surface='#131a26', raised='#1a2332', border='#263247', grid='#1f2a3c',
                 text='#e6ebf2', muted='#93a1b5', faint='#5d6b80', accent='#338ced', band='#338ced22',
                 eclipse='#3a4a6a55', neutral='#c3ccd8'),
    'light': dict(bg='#f4f6f9', surface='#ffffff', raised='#f8fafc', border='#dfe5ee', grid='#edf1f6',
                  text='#141a23', muted='#566275', faint='#8b96a8', accent='#257de0', band='#257de01f',
                  eclipse='#9fb3d633', neutral='#3b4656'),
}

FONT = "Inter, 'Segoe UI', system-ui, -apple-system, sans-serif"
MONO = "'JetBrains Mono', 'Cascadia Mono', Consolas, monospace"


def xyz(theme: str = 'dark') -> tuple:
    return SERIES[theme][:3]


def template(theme: str = 'dark') -> go.layout.Template:
    t = TOKENS[theme]
    axis = dict(gridcolor=t['grid'], zerolinecolor=t['border'], linecolor=t['border'], tickcolor=t['border'],
                tickfont=dict(color=t['muted'], size=11), title=dict(font=dict(color=t['muted'], size=11)),
                showspikes=True, spikemode='across', spikesnap='cursor', spikecolor=t['faint'],
                spikethickness=1, spikedash='solid')
    return go.layout.Template(layout=dict(
        font=dict(family=FONT, color=t['text'], size=12),
        paper_bgcolor='rgba(0,0,0,0)', plot_bgcolor='rgba(0,0,0,0)',
        colorway=list(SERIES[theme]),
        xaxis=axis, yaxis=axis,
        margin=dict(l=56, r=16, t=8, b=36),
        legend=dict(orientation='h', yanchor='bottom', y=1.0, xanchor='right', x=1.0,
                    font=dict(size=11, color=t['muted']), bgcolor='rgba(0,0,0,0)'),
        hoverlabel=dict(bgcolor=t['raised'], bordercolor=t['border'], font=dict(family=FONT, color=t['text'])),
        hovermode='x unified',
    ))


for _name in TOKENS:
    pio.templates[f'ngc_{_name}'] = template(_name)


def css() -> str:
    """CSS custom properties for both themes, switched by the body's `body--dark` class."""
    def block(theme):
        t = TOKENS[theme]
        lines = [f'  --{k}: {v};' for k, v in t.items()]
        lines += [f'  --series-{i + 1}: {c};' for i, c in enumerate(SERIES[theme])]
        lines += [f'  --status-{k}: {v};' for k, v in STATUS.items()]
        return '\n'.join(lines)
    return f':root, body.body--light {{\n{block("light")}\n}}\nbody.body--dark {{\n{block("dark")}\n}}\n'
