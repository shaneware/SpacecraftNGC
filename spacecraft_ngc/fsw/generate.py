"""
Generate the flight-software message code from messages.toml.

    python -m spacecraft_ngc.fsw.generate           # write the generated files
    python -m spacecraft_ngc.fsw.generate --check   # exit 1 if any generated file is stale

One schema, three outputs: Python dataclasses, a C++ header, and the interface
control document.  Both languages pack fields in schema order, little-endian,
with no padding, so bytes written by one are read by the other.
"""

import sys
import tomllib
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SCHEMA = HERE / 'messages.toml'
OUTPUTS = {
    'python': HERE / 'messages.py',
    'cpp': REPO / 'fsw_cpp' / 'include' / 'ngc' / 'messages.hpp',
    'icd': HERE / 'ICD.md',
}
BANNER = 'GENERATED from spacecraft_ngc/fsw/messages.toml by spacecraft_ngc/fsw/generate.py. Do not edit.'

# schema type -> (struct code, bytes, C++ type, Python type)
SCALARS = {
    'f64': ('d', 8, 'double', 'float'),
    'u8': ('B', 1, 'std::uint8_t', 'int'),
    'bool': ('?', 1, 'bool', 'bool'),
}


@dataclass(frozen=True)
class Field:
    name: str
    type: str
    count: int           # 1 = scalar
    count_name: str      # the constant's name when count came from one
    unit: str
    doc: str
    enum: bool


@dataclass(frozen=True)
class Message:
    name: str
    id: int
    doc: str
    fields: tuple[Field, ...]

    @property
    def size(self) -> int:
        return sum(_width(f) * f.count for f in self.fields)


def _width(f: Field) -> int:
    return 1 if f.enum else SCALARS[f.type][1]


def load(path: Path = SCHEMA):
    raw = tomllib.loads(path.read_text(encoding='utf-8'))
    constants = {k: v['value'] for k, v in raw.get('constants', {}).items()}
    enums = raw.get('enums', {})
    messages = []
    for m in raw['message']:
        fields = []
        for f in m['fields']:
            count = f.get('count', 1)
            count_name = count if isinstance(count, str) else ''
            if count_name:
                count = constants[count_name]
            is_enum = f['type'] in enums
            if not is_enum and f['type'] not in SCALARS:
                raise ValueError(f"{m['name']}.{f['name']}: unknown type {f['type']!r}")
            fields.append(Field(f['name'], f['type'], count, count_name, f.get('unit', ''),
                                f.get('doc', ''), is_enum))
        messages.append(Message(m['name'], m['id'], m['doc'], tuple(fields)))
    ids = [m.id for m in messages]
    if len(set(ids)) != len(ids):
        raise ValueError('message ids must be unique')
    return raw.get('constants', {}), enums, messages


# --------------------------------------------------------------------------- Python

def python_source(constants, enums, messages) -> str:
    out = [f'# {BANNER}', '"""Flight-software messages.  Schema and wire format: messages.toml; field tables: ICD.md."""',
           '', 'import struct', 'from dataclasses import dataclass, field', 'from enum import IntEnum',
           'from typing import ClassVar', '', 'import numpy as np', '', '']
    for name, c in constants.items():
        out.append(f"{name} = {c['value']}   # {c['doc']}")
    out += ['', '']
    for name, e in enums.items():
        out.append(f'class {name}(IntEnum):')
        out.append(f'    """{e["doc"]}"""')
        for i, (value, _) in enumerate(e['values']):
            out.append(f'    {value} = {i}')
        out += ['', '    @property', '    def label(self) -> str:',
                f'        return _{name.upper()}_LABELS[self]', '', '']
        labels = ', '.join(repr(label) for _, label in e['values'])
        out.append(f'_{name.upper()}_LABELS = ({labels})')
        out += ['', '']
    for m in messages:
        fmt = '<' + ''.join(('B' if f.enum else SCALARS[f.type][0]) * f.count for f in m.fields)
        out.append(f'_{m.name.upper()} = struct.Struct({fmt!r})')
        out += ['', '']
        out.append('@dataclass')
        out.append(f'class {m.name}:')
        out.append(f'    """{m.doc}"""')
        out.append(f'    MSG_ID: ClassVar[int] = {m.id}')
        out.append(f'    WIRE_SIZE: ClassVar[int] = {m.size}')
        out.append('')
        for f in m.fields:
            unit = f' [{f.unit}]' if f.unit and f.unit != '-' else ''
            if f.count > 1:
                # Arrays keep their element type: bool and integer arrays must not become floats.
                dtype = '' if f.type == 'f64' else ', dtype=bool' if f.type == 'bool' else ', dtype=int'
                default = f'field(default_factory=lambda: np.zeros({f.count}{dtype}))'
                py = 'np.ndarray'
            elif f.enum:
                default, py = f'{f.type}.{enums[f.type]["values"][0][0]}', f.type
            else:
                py = SCALARS[f.type][3]
                default = {'float': '0.0', 'int': '0', 'bool': 'False'}[py]
            out.append(f'    {f.name}: {py} = {default}   # {f.doc}{unit}')
        out += ['', '    def pack(self) -> bytes:', f'        return _{m.name.upper()}.pack(']
        for f in m.fields:
            out.append(f'            *self.{f.name},' if f.count > 1 else
                       f'            int(self.{f.name}),' if f.enum else f'            self.{f.name},')
        out += ['        )', '', '    @classmethod', f"    def unpack(cls, data: bytes) -> '{m.name}':",
                f'        v = _{m.name.upper()}.unpack(data)', '        return cls(']
        i = 0
        for f in m.fields:
            if f.count > 1:
                dtype = '' if f.type == 'f64' else ', dtype=bool' if f.type == 'bool' else ', dtype=int'
                expr = f'np.array(v[{i}:{i + f.count}]{dtype})'
            elif f.enum:
                expr = f'{f.type}(v[{i}])'
            else:
                expr = f'v[{i}]'
            out.append(f'            {f.name}={expr},')
            i += f.count
        out += ['        )', '', '']
    return '\n'.join(out).rstrip() + '\n'


# --------------------------------------------------------------------------- C++

def cpp_source(constants, enums, messages) -> str:
    out = [f'// {BANNER}', '// Flight-software messages.  Schema and wire format: spacecraft_ngc/fsw/messages.toml.',
           '#pragma once', '', '#include <array>', '#include <bit>', '#include <cstddef>', '#include <cstdint>',
           '#include <cstring>', '', 'namespace ngc {', '',
           'static_assert(std::endian::native == std::endian::little,',
           '              "the wire format is little-endian; add byte swapping for this target");', '']
    for name, c in constants.items():
        out.append(f"constexpr std::size_t {name} = {c['value']};  // {c['doc']}")
    out.append('')
    for name, e in enums.items():
        out.append(f'// {e["doc"]}')
        out.append(f'enum class {name} : std::uint8_t {{')
        for i, (value, label) in enumerate(e['values']):
            out.append(f'    {value} = {i},  // {label}')
        out += ['};', '']
    out += ['namespace wire {', 'template <typename T>',
            'inline void put(std::uint8_t*& p, const T& v) { std::memcpy(p, &v, sizeof(T)); p += sizeof(T); }',
            'template <typename T>',
            'inline void get(const std::uint8_t*& p, T& v) { std::memcpy(&v, p, sizeof(T)); p += sizeof(T); }',
            'inline void put(std::uint8_t*& p, bool v) { *p++ = v ? 1 : 0; }',
            'inline void get(const std::uint8_t*& p, bool& v) { v = *p++ != 0; }',
            '}  // namespace wire', '']
    for m in messages:
        out.append(f'// {m.doc}')
        out.append(f'struct {m.name} {{')
        out.append(f'    static constexpr std::uint16_t kMsgId = {m.id};')
        out.append(f'    static constexpr std::size_t kWireSize = {m.size};')
        for f in m.fields:
            ctype = f.type if f.enum else SCALARS[f.type][2]
            count = f.count_name or str(f.count)
            decl = f'std::array<{ctype}, {count}> {f.name}{{}};' if f.count > 1 else f'{ctype} {f.name}{{}};'
            unit = f' [{f.unit}]' if f.unit and f.unit != '-' else ''
            out.append(f'    {decl}  // {f.doc}{unit}')
        out += ['};', '']
        out.append(f'inline void pack(const {m.name}& m, std::uint8_t* out) {{')
        for f in m.fields:
            if f.count > 1 and f.enum:
                out.append(f'    for (const auto& x : m.{f.name}) wire::put(out, static_cast<std::uint8_t>(x));')
            elif f.count > 1:
                out.append(f'    for (const auto& x : m.{f.name}) wire::put(out, x);')
            elif f.enum:
                out.append(f'    wire::put(out, static_cast<std::uint8_t>(m.{f.name}));')
            else:
                out.append(f'    wire::put(out, m.{f.name});')
        out += ['}', '']
        out.append(f'inline bool unpack(const std::uint8_t* in, std::size_t len, {m.name}& m) {{')
        out.append(f'    if (len < {m.name}::kWireSize) return false;')
        for f in m.fields:
            if f.count > 1 and f.enum:
                out.append(f'    for (auto& x : m.{f.name}) {{ std::uint8_t e; wire::get(in, e); x = static_cast<{f.type}>(e); }}')
            elif f.count > 1:
                out.append(f'    for (auto& x : m.{f.name}) wire::get(in, x);')
            elif f.enum:
                out.append(f'    {{ std::uint8_t e; wire::get(in, e); m.{f.name} = static_cast<{f.type}>(e); }}')
            else:
                out.append(f'    wire::get(in, m.{f.name});')
        out += ['    return true;', '}', '']
    out.append('}  // namespace ngc')
    return '\n'.join(out) + '\n'


# --------------------------------------------------------------------------- ICD

def icd_source(constants, enums, messages) -> str:
    out = [f'<!-- {BANNER} -->', '', '# Flight-software interface control document', '',
           'The messages exchanged between the simulated spacecraft and the flight software.  Before the',
           'first step the simulation sends **FswParams**, the flight parameter table.  Each step it sends',
           '**SensorFrame** and **GroundCommand**; the flight software answers with **ActuatorCommand** and',
           '**Telemetry**.', '',
           'Wire format: fields in the order listed, little-endian, no padding. `f64` is an 8-byte IEEE',
           'double, `u8` and `bool` are one byte (bool is 0 or 1), and an enum is one byte holding the',
           "value's index.", '',
           'Stream framing (pipe, serial or UDP): each message is preceded by its id as a little-endian',
           '`u16`.  Every message has a fixed size, so the id also says how many bytes follow.  The flight',
           'software answers FswParams with FswInitResult, and each SensorFrame + GroundCommand pair with',
           'ActuatorCommand then Telemetry.', '',
           '## Constants', '', '| Name | Value | Meaning |', '|---|---|---|']
    for name, c in constants.items():
        out.append(f"| `{name}` | {c['value']} | {c['doc']} |")
    for name, e in enums.items():
        out += ['', f'## Enum `{name}`', '', e['doc'] + '.', '', '| Value | Name | Label |', '|---|---|---|']
        for i, (value, label) in enumerate(e['values']):
            out.append(f'| {i} | `{value}` | {label} |')
    for m in messages:
        out += ['', f'## `{m.name}` (id {m.id}, {m.size} bytes)', '', m.doc, '',
                '| Offset | Field | Type | Unit | Meaning |', '|---|---|---|---|---|']
        offset = 0
        for f in m.fields:
            count = f.count_name or f.count
            t = f'{f.type}[{count}]' if f.count > 1 else f.type
            out.append(f'| {offset} | `{f.name}` | {t} | {f.unit or "-"} | {f.doc} |')
            offset += _width(f) * f.count
    return '\n'.join(out) + '\n'


GENERATORS = {'python': python_source, 'cpp': cpp_source, 'icd': icd_source}


def render() -> dict[str, str]:
    schema = load()
    return {key: GENERATORS[key](*schema) for key in OUTPUTS}


def main(argv) -> int:
    rendered = render()
    stale = [OUTPUTS[k] for k, text in rendered.items()
             if not OUTPUTS[k].exists() or OUTPUTS[k].read_text(encoding='utf-8') != text]
    if '--check' in argv:
        for p in stale:
            print(f'stale: {p.relative_to(REPO)}')
        return 1 if stale else 0
    for key, text in rendered.items():
        OUTPUTS[key].parent.mkdir(parents=True, exist_ok=True)
        OUTPUTS[key].write_text(text, encoding='utf-8', newline='\n')
        print(f'wrote {OUTPUTS[key].relative_to(REPO)}')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
