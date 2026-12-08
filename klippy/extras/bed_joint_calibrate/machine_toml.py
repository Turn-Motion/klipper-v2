# machine.toml in, calibration overlay out
#
# machine.toml describes the design geometry; calibration/<serial>.toml
# holds one unit's measured values under the same keys and is applied on
# top.  The overlay is edited in place, as text, so its comments survive.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import re
import time

from .geometry import Geometry

SUPPORTS = ('A', 'B', 'Z')
REQUIRED_LIFT_AXIS = [0.0, 0.0, -1.0]
REQUIRED_SLIDE_AXIS = {'A': [1.0, 0.0, 0.0], 'B': [1.0, 0.0, 0.0],
                       'Z': [0.0, 1.0, 0.0]}
DEFAULT_DEPTH_SIGMA = 0.1       # mm, for pivot_z_measured without a sigma


# ---- Reading TOML ----

def parse_toml(text: str) -> dict:
    """tomllib when available (Python 3.11+), else the subset parser."""
    try:
        import tomllib
    except ImportError:
        return _SubsetParser().parse(text)
    return tomllib.loads(text)


def load_toml(path: str) -> dict:
    with open(path, 'r', encoding='utf-8') as fh:
        return parse_toml(fh.read())


def strip_comment(line: str) -> str:
    """The line up to a '#' that is not inside a string."""
    out, quote = [], None
    for ch in line:
        if quote:
            if ch == quote:
                quote = None
        elif ch in '"\'':
            quote = ch
        elif ch == '#':
            break
        out.append(ch)
    return ''.join(out)


class _SubsetParser:
    """The part of TOML that machine.toml uses: tables, dotted keys,
    strings, numbers, booleans, arrays and inline tables."""

    _INLINE_KEY = re.compile(r'\s*([A-Za-z0-9_\-]+|"[^"]*")\s*=\s*')
    _SCALAR = re.compile(r'[+-]?[0-9_.eE+-]+|true|false')
    _INTEGER = re.compile(r'[+-]?\d+')
    _ESCAPES = {'n': '\n', 't': '\t', '"': '"', '\\': '\\'}
    _SPACE = ' \t\r\n'

    def parse(self, text: str) -> dict:
        root = {}
        table = root
        pending = ''
        for raw in text.splitlines():
            line = strip_comment(raw).strip()
            if pending:
                line = pending + '\n' + line
                pending = ''
            if not line:
                continue
            if self._is_open(line):
                pending = line      # a value continues on the next line
                continue
            if line.startswith('[') and '=' not in line:
                table = root
                for part in line.strip('[]').split('.'):
                    table = table.setdefault(part.strip().strip('"'), {})
                continue
            key, _, rest = line.partition('=')
            node = table
            parts = [p.strip().strip('"') for p in key.split('.')]
            for part in parts[:-1]:
                node = node.setdefault(part, {})
            node[parts[-1]], _ = self._value(rest, 0)
        return root

    @staticmethod
    def _is_open(line: str) -> bool:
        _, _, rest = line.partition('=')
        return (rest.count('[') > rest.count(']')
                or rest.count('{') > rest.count('}'))

    def _skip(self, src, i, extra=''):
        while src[i] in self._SPACE + extra:
            i += 1
        return i

    def _value(self, src: str, i: int):
        """Parse one value at src[i]; return (value, next index)."""
        i = self._skip(src, i)
        ch = src[i]
        if ch == '"':
            return self._basic_string(src, i)
        if ch == "'":
            end = src.index("'", i + 1)
            return src[i + 1:end], end + 1
        if ch == '[':
            return self._array(src, i)
        if ch == '{':
            return self._inline_table(src, i)
        match = self._SCALAR.match(src, i)
        if not match:
            raise ValueError("bad TOML value at %r" % src[i:i + 20])
        token = match.group(0)
        if token in ('true', 'false'):
            return token == 'true', match.end()
        token = token.replace('_', '')
        if self._INTEGER.fullmatch(token):
            return int(token), match.end()
        return float(token), match.end()

    def _basic_string(self, src, i):
        chars = []
        i += 1
        while src[i] != '"':
            if src[i] == '\\':
                i += 1
                chars.append(self._ESCAPES.get(src[i], src[i]))
            else:
                chars.append(src[i])
            i += 1
        return ''.join(chars), i + 1

    def _array(self, src, i):
        out = []
        i += 1
        while True:
            i = self._skip(src, i, ',')
            if src[i] == ']':
                return out, i + 1
            value, i = self._value(src, i)
            out.append(value)

    def _inline_table(self, src, i):
        out = {}
        i += 1
        while True:
            i = self._skip(src, i, ',')
            if src[i] == '}':
                return out, i + 1
            match = self._INLINE_KEY.match(src, i)
            if not match:
                raise ValueError("bad inline table at %d" % i)
            out[match.group(1).strip('"')], i = self._value(src,
                                                            match.end())


def merge(base: dict, overlay: dict) -> dict:
    """base with overlay applied on top, table by table."""
    out = dict(base)
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = value
    return out


# ---- machine.toml -> Geometry ----

def geometry_from_machine(machine: dict, overlay: dict | None = None):
    """(Geometry, meta) from machine.toml with the unit's overlay applied.

    meta carries what is not geometry:
      rotation_distance  {support: value} found in the files
      depth_measured     {support: (pivot_z, sigma)} from pivot_z_measured,
                         used as fit priors
      unit               the overlay's [unit] table
      warnings           inconsistencies worth showing the operator
    Only the three-point tilting table with vertical lifts, A/B sliding in
    X and Z sliding in Y is supported.
    """
    data = merge(machine, overlay or {})
    supports = data.get('table', {}).get('supports', {})
    values = {}
    meta = {'rotation_distance': {}, 'depth_measured': {}, 'warnings': []}
    for name in SUPPORTS:
        support = supports.get(name)
        if support is None:
            raise ValueError("machine.toml: [table.supports.%s] missing"
                             % name)
        _check_axes(name, support)
        joint = name.lower()
        position = [float(v) for v in support.get('position', [0, 0])]
        pivot = [float(v) for v in support['pivot']]
        values['pos_' + joint] = (position[0], position[1])
        values['x_' + joint] = position[0] + pivot[0]
        values['y_' + joint] = position[1] + pivot[1]
        values['z_' + joint] = pivot[2]
        values['o_' + joint] = float(support.get('zero_offset', 0.0))
        if 'home' in support:
            home = float(support['home'])
            values['home_' + joint] = home
            limits = support.get('limits')
            if limits and not float(limits[0]) <= home <= float(limits[1]):
                meta['warnings'].append(
                    "support %s: home %.3f outside limits %s"
                    % (name, home, limits))
        if 'rotation_distance' in support:
            meta['rotation_distance'][name] = float(
                support['rotation_distance'])
        if 'pivot_z_measured' in support:
            meta['depth_measured'][name] = (
                float(support['pivot_z_measured']),
                float(support.get('pivot_z_sigma', DEFAULT_DEPTH_SIGMA)))
    if values['o_z'] != 0.0:
        meta['warnings'].append("support Z: zero_offset is the height "
                                "reference and is held at its value")
    meta['unit'] = dict(data.get('unit', {}))
    return Geometry(**values), meta


def _check_axes(name, support):
    lift = [float(v) for v in support.get('lift_axis', REQUIRED_LIFT_AXIS)]
    if lift != REQUIRED_LIFT_AXIS:
        raise ValueError("support %s: only lift_axis [0, 0, -1] is "
                         "supported" % name)
    wanted = REQUIRED_SLIDE_AXIS[name]
    slide = [float(v) for v in support.get('slide_axis', wanted)]
    if slide != wanted:
        raise ValueError("support %s: slide_axis must be %s"
                         % (name, [int(v) for v in wanted]))


# ---- Writing the overlay ----

def format_number(value: float) -> str:
    """Up to four decimals, without trailing zeros."""
    text = "%.4f" % value
    text = text.rstrip('0').rstrip('.') if '.' in text else text
    return '0' if text in ('-0', '') else text


def overlay_updates(result, meta=None, source=None) -> dict:
    """{section: {key: TOML value text}} for a FitResult."""
    geometry = result.geometry
    meta = meta or {}
    rotation = meta.get('rotation_distance', {})
    endstops = meta.get('position_endstop', {})
    today = time.strftime('%Y-%m-%d')

    def sigma(name):
        if result.tied_y and name in ('y_a', 'y_b'):
            name = 'y_ab'
        value = result.sigma(name)
        # 0 = held at its configured value, not measured in this run.
        return format_number(0.0 if value is None else value)

    updates = {}
    for support in SUPPORTS:
        joint = support.lower()
        x, y, z = geometry.pivot(joint)
        position = getattr(geometry, 'pos_' + joint)
        offset_sigma = '0' if joint == 'z' else sigma('o_' + joint)
        section = {
            'pivot': "[%s, %s, %s]" % (format_number(x - position[0]),
                                        format_number(y - position[1]),
                                        format_number(z)),
            'zero_offset': format_number(getattr(geometry, 'o_' + joint)),
            'source': '"%s"' % (source or "bed_joint_calibrate %s" % today),
            'sigma': "{ pivot = [%s, %s, %s], zero_offset = %s }" % (
                sigma('x_' + joint), sigma('y_' + joint),
                sigma('z_' + joint), offset_sigma),
        }
        if support in rotation:
            section['rotation_distance'] = format_number(rotation[support])
        if support in endstops:
            # zero_offset is relative to the endstop in use for this run.
            section['position_endstop'] = format_number(
                float(endstops[support]))
        updates['table.supports.' + support] = section
    updates['unit'] = {
        'measured': '"%s"' % today,
        'method': '"bed_joint_calibrate (bed-fixed spots, least squares)"'}
    return updates


_SECTION_HEADER = re.compile(r'^\s*\[([^\[\]]+)\]\s*(#.*)?$')
COMMENT_COLUMN = 29


def patch_toml_text(text: str, updates: dict) -> str:
    """Set keys in a TOML file's text, keeping comments and layout.

    An existing `key = ...` line in its section is replaced (the trailing
    comment kept); a missing key is added at the end of the section; a
    missing section is appended.  Only single-line values are replaced.
    """
    lines = text.splitlines()
    bounds = _section_bounds(lines)
    edits = []          # (line index, replacement or None, lines to add)
    appended = []
    for section, pairs in updates.items():
        if section not in bounds:
            appended.append("")
            appended.append("[%s]" % section)
            appended.extend("%s = %s" % kv for kv in pairs.items())
            continue
        start, end = bounds[section]
        while end - 1 > start and not lines[end - 1].strip():
            end -= 1    # insert before the section's trailing blank lines
        missing = []
        for key, value in pairs.items():
            hit = _find_key(lines, start + 1, end, key)
            if hit is None:
                missing.append("%s = %s" % (key, value))
            else:
                edits.append((hit, _replace_value(lines[hit], key, value),
                              []))
        if missing:
            edits.append((end - 1, None, missing))
    # Apply from the bottom so earlier indices stay valid.
    for index, replacement, extra in sorted(edits, key=lambda e: -e[0]):
        if replacement is not None:
            lines[index] = replacement
        lines[index + 1:index + 1] = extra
    return "\n".join(lines + appended) + "\n"


def _section_bounds(lines):
    """{section name: (header line, one past its last line)}."""
    bounds = {}
    current = None
    for i, line in enumerate(lines):
        match = _SECTION_HEADER.match(line)
        if match:
            current = match.group(1).strip()
            bounds[current] = (i, len(lines))
        elif current is not None:
            bounds[current] = (bounds[current][0], i + 1)
    return bounds


def _find_key(lines, start, end, key):
    pattern = re.compile(r'^\s*%s\s*=' % re.escape(key))
    for i in range(start, end):
        if pattern.match(lines[i]):
            return i
    return None


def _replace_value(line, key, value):
    new = "%s = %s" % (key, value)
    code = strip_comment(line)
    comment = line[len(code):].lstrip()
    if not comment:
        return new
    return new + ' ' * max(1, COMMENT_COLUMN - len(new)) + comment


def overlay_text(result, meta=None, existing: str | None = None,
                 source=None) -> str:
    """The calibration overlay for a FitResult: `existing` updated in
    place, or a new file when there is none."""
    if existing is None:
        serial = (meta or {}).get('unit', {}).get('serial', 'UNKNOWN')
        existing = ("# Calibration overlay written by bed_joint_calibrate.\n"
                    "[unit]\nserial = \"%s\"\n" % serial)
    return patch_toml_text(existing, overlay_updates(result, meta, source))
