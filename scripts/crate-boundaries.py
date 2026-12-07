#!/usr/bin/env python3
"""Report every `crate::` reference that crosses a future crate boundary
the wrong way (docs/split/design.md, Phase A, step A1).

rsemu is to be split into per-family crates that form a DAG (§1.2). Phase A
makes the monolith's module graph *be* that DAG before anything is extracted,
and this script is how progress is measured: it maps every file under `src/`
to the crate it will live in (`scripts/split-cratemap.py`), finds every
`crate::…` path in it, and prints the ones the target dependency graph does
not allow.

Each reference is classified:

* **doc**  — in a comment (`///`, `//!`, `//`). An intra-doc link that points
  up is rewritten at extraction (§4); it never blocks the DAG, so docs are
  counted but not reported.
* **test** — inside a `#[cfg(test)]` (or `cfg(all(test, …))`) item, or in a
  file only a test module declares (`tests.rs`, `mod tests;`, and so on). A
  test edge becomes a dev-dependency, which is fine unless the target crate
  already depends on the source one: then the dev-dependent crate compiles
  against a second copy of itself (§2.5, §7 Q12). Only those are reported.
* **code** — everything else. Reported when the edge is not in the DAG.

Usage:
    python3 -I scripts/crate-boundaries.py [--strict] [--list | --summary | --visibility]

Report mode (the default) always exits 0: Phase A has not finished. Step A14
turns on `--strict`, which exits 1 when anything is reported. `--summary`
prints only the per-pair counts; `--list` only the individual references.

`--visibility` (step A13, §4) lists instead every reference from one crate
to an item of another that is declared narrower than `pub` — `pub(crate)`,
`pub(super)` or private — whether the reference is code or test: a
dev-dependency sees only `pub` items too. It reads declarations, so it sees
the modules on a path and the item a path ends in; a method or a field
reached through one is the compiler's to find at extraction.

Python 3 standard library only, and no imports from the tree: the mapping is
read as data.
"""

import collections
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, 'src')

_map = {}
with open(os.path.join(ROOT, 'scripts', 'split-cratemap.py'), encoding='utf-8') as f:
    exec(compile(f.read(), 'split-cratemap.py', 'exec'), _map)  # noqa: S102 — our own data file
crate_of = _map['crate_of']

# ---------------------------------------------------------------------------
# The target graph (§1.2's "normal deps" column, optional deps included, after
# the inversions of §2). An edge not listed here is a code edge to remove.
# Step A5 added the optional board edges §1.2 missed: a family's `register`
# registers the families its boards' descriptions name (design §12.3).
# ---------------------------------------------------------------------------

CPUS = ['cpu-' + c for c in ('mos6502', 'w65c816', 'z80', 'sm83', 'spc700', 'mips',
                             'sh4a', 'xtensa', 'm68k', 'riscv', 'x86', 'arm')]
SHARED = ['dev-platform', 'dev-storage', 'dev-display', 'dev-periph', 'dev-usb',
          'dev-secure']

DEPS = {
    'float': [],
    'core': [],
    'ir': ['core'],
    'jit': ['core', 'ir'],
    'bus': ['core'],
    'host': ['core'],
    'usermode': ['core'],
    'accel': ['core', 'cpu-x86', 'float'],
    'fw-pcbios': ['core'],
    'dev-platform': ['core', 'bus', 'cpu-riscv', 'cpu-arm', 'cpu-z80', 'dev-storage'],
    'dev-storage': ['core', 'bus'],
    'dev-display': ['core', 'bus', 'cpu-riscv'],
    'dev-periph': ['core', 'bus'],
    'dev-usb': ['core', 'bus', 'cpu-riscv', 'dev-platform'],
    'dev-secure': ['core', 'bus', 'cpu-arm'],
    'dev-stm32': ['core', 'bus', 'dev-storage', 'dev-periph', 'dev-display', 'cpu-arm',
                  'dev-usb', 'dev-secure', 'cpu-riscv'],
    'dev-rp2': ['core', 'bus', 'cpu-arm', 'dev-platform', 'dev-display', 'cpu-riscv',
                'dev-storage', 'dev-secure', 'dev-usb'],
    'dev-esp32': ['core', 'bus', 'cpu-xtensa', 'float', 'dev-periph', 'dev-display',
                  'dev-storage', 'dev-usb'],
    'dev-k210': ['core', 'bus', 'dev-platform', 'dev-periph', 'cpu-riscv', 'dev-storage',
                 'dev-display'],
    'dev-samd51': ['core', 'bus', 'dev-storage', 'cpu-arm', 'dev-secure', 'dev-display'],
    'dev-nrf52': ['core', 'bus', 'cpu-arm'],
    'dev-bcm2835': ['core', 'bus', 'dev-storage', 'dev-periph', 'dev-platform', 'cpu-arm',
                    'dev-usb', 'dev-display'],
    'dev-rcar': ['core', 'bus', 'dev-storage', 'cpu-sh4a', 'cpu-arm', 'dev-periph',
                 'dev-platform'],
    'dev-pc': ['core', 'bus', 'dev-storage', 'fw-pcbios', 'cpu-x86', 'dev-usb', 'dev-platform'],
    'dev-amiga': ['core', 'bus', 'dev-storage', 'cpu-m68k'],
    'dev-mac': ['core', 'bus', 'dev-storage', 'cpu-m68k'],
    'dev-nes': ['core', 'cpu-mos6502'],
    'dev-snes': ['core', 'cpu-w65c816', 'cpu-spc700'],
    'dev-gb': ['core', 'cpu-sm83'],
    'dev-sms': ['core', 'cpu-z80'],
    'dev-apple': ['core', 'cpu-mos6502'],
    'ffi': ['core'],
}
for _cpu in CPUS:
    DEPS[_cpu] = ['core', 'float', 'ir', 'jit']
# The CLI/frontend may name anything (§8).
DEPS['umbrella'] = sorted(set(DEPS) - {'umbrella'})


def _reach():
    """Transitive closure of DEPS: crate -> every crate it can reach."""
    out = {}

    def walk(c, seen):
        for d in DEPS.get(c, []):
            if d not in seen:
                seen.add(d)
                walk(d, seen)
        return seen

    for c in DEPS:
        out[c] = walk(c, set())
    return out


REACH = _reach()


def _check_dag():
    for c, r in REACH.items():
        if c in r:
            sys.exit(f'crate-boundaries.py: the target graph itself has a cycle through {c}')


# ---------------------------------------------------------------------------
# Lexing: blank out strings and comments, keep comments aside for `doc`.
# ---------------------------------------------------------------------------

def sanitize(src):
    """Return (code, comments): `code` is `src` with every comment and string
    literal replaced by spaces (newlines kept, so offsets and line numbers
    still match); `comments` is a list of (offset, text)."""
    out = list(src)
    comments = []
    i, n = 0, len(src)

    def blank(a, b):
        for k in range(a, b):
            if out[k] != '\n':
                out[k] = ' '

    while i < n:
        c = src[i]
        if c == '/' and src.startswith('//', i):
            j = src.find('\n', i)
            j = n if j < 0 else j
            comments.append((i, src[i:j]))
            blank(i, j)
            i = j
        elif c == '/' and src.startswith('/*', i):
            depth, j = 1, i + 2
            while j < n and depth:
                if src.startswith('/*', j):
                    depth, j = depth + 1, j + 2
                elif src.startswith('*/', j):
                    depth, j = depth - 1, j + 2
                else:
                    j += 1
            comments.append((i, src[i:j]))
            blank(i, j)
            i = j
        elif c == 'r' and i + 1 < n and src[i + 1] in '#"' and re.match(r'r#*"', src[i:i + 260]) \
                and not _ident_before(src, i):
            m = re.match(r'r(#*)"', src[i:])
            close = '"' + m.group(1)
            j = src.find(close, i + len(m.group(0)))
            j = n if j < 0 else j + len(close)
            blank(i, j)
            i = j
        elif c == 'b' and src.startswith('br', i) and src[i + 2:i + 3] in ('#', '"') and re.match(r'br#*"', src[i:i + 260]) \
                and not _ident_before(src, i):
            m = re.match(r'br(#*)"', src[i:])
            close = '"' + m.group(1)
            j = src.find(close, i + len(m.group(0)))
            j = n if j < 0 else j + len(close)
            blank(i, j)
            i = j
        elif c == '"':
            j = i + 1
            while j < n and src[j] != '"':
                j += 2 if src[j] == '\\' else 1
            blank(i, j + 1)
            i = j + 1
        elif c == "'":
            # A char literal, or a lifetime / loop label.
            m = re.match(r"'(\\(x[0-9a-fA-F]{2}|u\{[0-9a-fA-F]*\}|.)|[^\\\n])'", src[i:i + 16])
            if m:
                blank(i, i + len(m.group(0)))
                i += len(m.group(0))
            else:
                i += 1
        else:
            i += 1
    return ''.join(out), comments


def _ident_before(src, i):
    return i > 0 and (src[i - 1].isalnum() or src[i - 1] == '_')


# ---------------------------------------------------------------------------
# Test regions
# ---------------------------------------------------------------------------

def requires_test(expr):
    """Whether a `cfg(...)` predicate can only hold under `cfg(test)`."""
    expr = expr.strip()
    if expr == 'test':
        return True
    m = re.match(r'^(all|any|not)\s*\((.*)\)$', expr, re.S)
    if not m:
        return False
    kind, body = m.group(1), m.group(2)
    if kind == 'not':
        return False
    parts = _split_top(body)
    if kind == 'all':
        return any(requires_test(p) for p in parts)
    return bool(parts) and all(requires_test(p) for p in parts)


def _split_top(body):
    parts, depth, cur = [], 0, ''
    for ch in body:
        if ch in '([{':
            depth += 1
        elif ch in ')]}':
            depth -= 1
        if ch == ',' and depth == 0:
            parts.append(cur)
            cur = ''
        else:
            cur += ch
    if cur.strip():
        parts.append(cur)
    return parts


def _match_close(code, i):
    """Index just past the bracket closing the one at `code[i]`."""
    depth, n = 0, len(code)
    while i < n:
        ch = code[i]
        if ch in '([{':
            depth += 1
        elif ch in ')]}':
            depth -= 1
            if depth == 0:
                return i + 1
        i += 1
    return n


ATTR = re.compile(r'#\s*(!?)\s*\[')


def _attrs_then_item(code, i):
    """Skip attributes from `i`; return (attribute texts, item start)."""
    attrs = []
    while True:
        m = re.compile(r'\s*#\s*\[').match(code, i)
        if not m:
            return attrs, i
        lb = code.index('[', m.start())
        end = _match_close(code, lb)
        attrs.append(code[lb + 1:end - 1])
        i = end


def _item_end(code, i):
    """End of the item starting at `i`: its first `;` at depth 0, or the close
    of its first top-level `{…}` block."""
    depth, n = 0, len(code)
    while i < n:
        ch = code[i]
        if ch == '{' and depth == 0:
            return _match_close(code, i)
        if ch in '([{':
            depth += 1
        elif ch in ')]}':
            depth -= 1
            if depth < 0:
                return i
        elif ch == ';' and depth == 0:
            return i + 1
        i += 1
    return n


def _cfg_expr(attr):
    m = re.match(r'\s*cfg\s*\((.*)\)\s*$', attr, re.S)
    return m.group(1) if m else None


def scan_file(path, rel, whole_test):
    """Return (references, test-gated child modules, all child modules).

    A reference is (line, kind, target path segments)."""
    with open(path, encoding='utf-8', errors='replace') as f:
        src = f.read()
    code, comments = sanitize(src)

    test_ranges = []
    child_test, child_all = [], []
    for m in ATTR.finditer(code):
        inner = m.group(1) == '!'
        lb = code.index('[', m.start())
        end = _match_close(code, lb)
        expr = _cfg_expr(code[lb + 1:end - 1])
        if inner:
            if expr is not None and requires_test(expr):
                whole_test = True
            continue
        attrs, start = _attrs_then_item(code, m.start())
        is_test = any((e := _cfg_expr(a)) is not None and requires_test(e) for a in attrs)
        if is_test:
            test_ranges.append((m.start(), _item_end(code, start)))

    # Out-of-line modules, with the attributes in front of each.
    for m in re.finditer(r'(?:^|[;{}\]\s])((?:pub(?:\([^)]*\))?\s+)?mod\s+([A-Za-z_][A-Za-z0-9_]*)\s*;)',
                         code):
        name = m.group(2)
        # Gather the attribute run in front of the declaration.
        k = m.start(1)
        head = code[:k]
        attrs = []
        while True:
            t = head.rstrip()
            if not t.endswith(']'):
                break
            # walk back to the matching '#['
            depth, j = 0, len(t) - 1
            while j >= 0:
                if t[j] == ']':
                    depth += 1
                elif t[j] == '[':
                    depth -= 1
                    if depth == 0:
                        break
                j -= 1
            h = t[:j].rstrip()
            if not h.endswith('#'):
                break
            attrs.append(t[j + 1:-1])
            head = h[:-1]
        target = _module_file(path, rel, name, attrs)
        if target is None:
            continue
        gated = any((e := _cfg_expr(a)) is not None and requires_test(e) for a in attrs) \
            or any(a0 <= m.start(1) < a1 for a0, a1 in test_ranges)
        child_all.append(target)
        if gated:
            child_test.append(target)

    line_starts = [0]
    for idx, ch in enumerate(src):
        if ch == '\n':
            line_starts.append(idx + 1)

    def line_of(off):
        lo, hi = 0, len(line_starts) - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if line_starts[mid] <= off:
                lo = mid
            else:
                hi = mid - 1
        return lo + 1

    def in_test(off):
        return whole_test or any(a <= off < b for a, b in test_ranges)

    # Inline modules (`mod tests { … }`), so `super::` counts from the right
    # place.
    inline = []
    for m in re.finditer(r'(?<![A-Za-z0-9_])mod\s+([A-Za-z_][A-Za-z0-9_]*)\s*\{', code):
        lb = code.index('{', m.start())
        inline.append((lb, _match_close(code, lb), m.group(1)))

    def module_at(off):
        here = list(file_module(rel))
        for a, b, name in inline:
            if a <= off < b:
                here.append(name)
        return here

    # A `pub use` is a re-export: a path-preserving alias that the umbrella
    # takes over at extraction (§8.3), not a dependency of the code around it.
    reexports = [(m.start(), _item_end(code, m.end()))
                 for m in re.finditer(r'(?<![A-Za-z0-9_])pub(?:\([^)]*\))?\s+use\b', code)]

    def kind_at(off):
        if any(a <= off < b for a, b in reexports):
            return 'reexport'
        return 'test' if in_test(off) else 'code'

    children = {os.path.basename(os.path.dirname(c)) if c.endswith('mod.rs')
                else os.path.basename(c).removesuffix('.rs') for c in child_all}
    children |= {name for _, _, name in inline}

    refs = []
    for off, segs in crate_paths(code):
        refs.append((line_of(off), kind_at(off), segs))
    if rel.split('/')[0] != 'bin':
        for off, segs in relative_paths(code, children, module_at):
            refs.append((line_of(off), kind_at(off), segs))
    for coff, text in comments:
        for off, segs in crate_paths(text):
            refs.append((line_of(coff + off), 'doc', segs))
    return refs, child_test, child_all, whole_test


def file_module(rel):
    """The module path of a file under `src/`, from where it sits."""
    parts = rel.removesuffix('.rs').split('/')
    if parts[-1] in ('mod', 'lib'):
        parts = parts[:-1]
    return parts


RELATIVE = re.compile(
    r'(?<![A-Za-z0-9_:$.])((?:super\s*::\s*)+|self\s*::\s*|([a-z_][a-z0-9_]*)\s*::\s*)')


def relative_paths(code, children, module_at):
    """`super::…`, `self::…`, and `child::…` for a module this file declares,
    made absolute."""
    for m in RELATIVE.finditer(code):
        head = m.group(1)
        if not (head.startswith('super') or head.startswith('self') or m.group(2) in children):
            continue
        base = module_at(m.start())
        if head.startswith('super'):
            ups = head.count('super')
            if ups > len(base):
                continue
            base = base[:len(base) - ups]
        elif not head.startswith('self'):
            base = base + [m.group(2)]
        for segs in _expand(code, m.end(), base):
            yield m.start(), segs


PATH = re.compile(r'(?<![A-Za-z0-9_])\$?crate\s*::\s*')


def crate_paths(text):
    """Every path `crate::a::b…` in `text`, brace groups expanded."""
    for m in PATH.finditer(text):
        yield from ((m.start(), segs) for segs in _expand(text, m.end(), []))


def _expand(text, i, prefix):
    segs = list(prefix)
    while True:
        m = re.compile(r'\s*([A-Za-z_][A-Za-z0-9_]*)').match(text, i)
        if m:
            segs.append(m.group(1))
            i = m.end()
            m2 = re.compile(r'\s*::\s*').match(text, i)
            if m2:
                i = m2.end()
                continue
            return [segs]
        m = re.compile(r'\s*\{').match(text, i)
        if m:
            lb = text.index('{', i)
            end = _match_close(text, lb)
            out = []
            for part in _split_top(text[lb + 1:end - 1]):
                part = part.strip()
                if not part or part == 'self':
                    if segs:
                        out.append(segs)
                    continue
                out.extend(_expand(part, 0, segs))
            return out
        return [segs] if segs else []


def _module_file(path, rel, name, attrs):
    here = os.path.dirname(path)
    for a in attrs:
        m = re.match(r'\s*path\s*=\s*"([^"]*)"', a)
        if m:
            return os.path.normpath(os.path.join(here, m.group(1)))
    base = os.path.basename(path)
    if base in ('mod.rs', 'lib.rs', 'main.rs') or rel.startswith('bin/'):
        d = here
    else:
        d = os.path.join(here, base[:-3])
    for cand in (os.path.join(d, name + '.rs'), os.path.join(d, name, 'mod.rs')):
        if os.path.exists(cand):
            return cand
    return None


# ---------------------------------------------------------------------------
# Resolving a path to the file (and so the crate) it names
# ---------------------------------------------------------------------------

ROOT_ITEMS = {'Error': 'core', 'Result': 'core', 'VERSION': 'umbrella',
              'build_info': 'umbrella'}


# module path -> {name: absolute path segments} for every `pub use`, so a
# path through a re-export (`machine::default_migrations`) is charged to the
# crate that defines the item rather than to the one that re-exports it.
REEXPORTS = collections.defaultdict(dict)


def target_crate(segs, depth=0):
    if not segs:
        return None
    if len(segs) == 1 and segs[0] in ROOT_ITEMS:
        return ROOT_ITEMS[segs[0]]
    best, used = None, 0
    for k in range(1, len(segs) + 1):
        stem = os.path.join(SRC, *segs[:k])
        if os.path.isfile(stem + '.rs'):
            best, used = '/'.join(segs[:k]) + '.rs', k
        elif os.path.isfile(os.path.join(stem, 'mod.rs')):
            best, used = '/'.join(segs[:k]) + '/mod.rs', k
        else:
            break
    if best is not None and used < len(segs) and depth < 8:
        alias = REEXPORTS.get(tuple(segs[:used]), {}).get(segs[used])
        if alias is not None and alias != segs[:used + 1]:
            return target_crate(alias + segs[used + 1:], depth + 1)
    if best is None or best in GLUE:
        # Nothing but the module tree itself: `use super::*` at the top of a
        # family, or a name only the crate root declares.
        return None
    return crate_of(best)


# Files that only declare modules: what a path stopping at them names is not
# known from the path alone.
GLUE = {'lib.rs', 'dev/mod.rs', 'cpu/mod.rs', 'bus/mod.rs', 'host/mod.rs'}


# ---------------------------------------------------------------------------
# Visibility (step A13): an item another crate names must be `pub`
# ---------------------------------------------------------------------------

DEF = re.compile(
    r'(?<![A-Za-z0-9_])(pub\s*(?:\(\s*(?:crate|super|self|in\s[^)]*)\s*\))?\s+)?'
    r'(?:(?:const|unsafe|async|extern\s*(?:"[^"]*")?)\s+)*'
    r'(fn|struct|enum|union|trait|type|const|static|mod)\s+([A-Za-z_][A-Za-z0-9_]*)\b')

_CODE = {}


def _code_of(rel):
    if rel not in _CODE:
        with open(os.path.join(SRC, rel), encoding='utf-8', errors='replace') as f:
            _CODE[rel] = sanitize(f.read())[0]
    return _CODE[rel]


def _visibility(rel, name):
    """How `name` is declared in `src/<rel>`: 'pub', 'restricted' (`pub(…)` or
    private), or None when the file has no definition of it (a re-export, a
    method, a variant: left to the compiler)."""
    seen = set()
    code = _code_of(rel)
    # A plain `pub use` of the name makes it public under that name whatever
    # the module behind it is (`ir::verify`, the function, out of the
    # private `mod verify`).
    for m in re.finditer(r'(?<![A-Za-z0-9_])pub\s+use\b([^;]*);', code):
        if re.search(r'(?<![A-Za-z0-9_])' + re.escape(name) + r'(?![A-Za-z0-9_])', m.group(1)):
            return 'pub'
    for m in DEF.finditer(code):
        if m.group(3) != name:
            continue
        vis = m.group(1)
        seen.add('pub' if vis is not None and '(' not in vis else 'restricted')
    if not seen:
        return None
    return 'pub' if 'pub' in seen else 'restricted'


def restricted_items(segs):
    """The segments of `crate::segs…` that are declared narrower than `pub`:
    each module on the way down (declared in its parent's file) and the item
    the path ends in (declared in the module's file)."""
    out = []
    files = []
    for k in range(1, len(segs) + 1):
        stem = os.path.join(SRC, *segs[:k])
        if os.path.isfile(stem + '.rs'):
            files.append('/'.join(segs[:k]) + '.rs')
        elif os.path.isfile(os.path.join(stem, 'mod.rs')):
            files.append('/'.join(segs[:k]) + '/mod.rs')
        else:
            break
    parents = ['lib.rs'] + files
    for k, f in enumerate(files):
        if _visibility(parents[k], segs[k]) == 'restricted':
            out.append('::'.join(segs[:k + 1]))
    if files and len(files) < len(segs):
        name = segs[len(files)]
        if _visibility(files[-1], name) == 'restricted':
            out.append('::'.join(segs[:len(files) + 1]))
    return out


# ---------------------------------------------------------------------------

def main(argv):
    strict = '--strict' in argv
    want_vis = '--visibility' in argv
    want_list = '--summary' not in argv and not want_vis
    want_summary = '--list' not in argv and not want_vis
    _check_dag()

    files = []
    for dp, dn, fn in os.walk(SRC):
        dn.sort()
        for f in sorted(fn):
            if f.endswith('.rs'):
                files.append(os.path.join(dp, f))

    # Scan everything once, then work out which files only a test module
    # declares: their references are test references wherever they sit.
    test_files = set()
    children = {}
    scanned = {}
    for p in files:
        rel = os.path.relpath(p, SRC).replace(os.sep, '/')
        refs, ct, ca, wt = scan_file(p, rel, False)
        scanned[p] = refs
        for _, kind, segs in refs:
            if kind == 'reexport' and len(segs) > 1:
                REEXPORTS[tuple(file_module(rel))].setdefault(segs[-1], segs)
        children[p] = ca
        test_files.update(os.path.normpath(c) for c in ct)
        if wt:
            test_files.add(os.path.normpath(p))
    # Everything below a test module is test, too.
    stack = list(test_files)
    while stack:
        p = stack.pop()
        for c in children.get(p, []):
            c = os.path.normpath(c)
            if c not in test_files:
                test_files.add(c)
                stack.append(c)

    counts = collections.defaultdict(collections.Counter)
    reported = []
    unknown = collections.Counter()
    narrow = []
    for p in files:
        rel = os.path.relpath(p, SRC).replace(os.sep, '/')
        src_crate = crate_of(rel)
        is_test = os.path.normpath(p) in test_files
        for line, kind, segs in scanned[p]:
            if is_test and kind != 'doc':
                kind = 'test'
            dst = target_crate(segs)
            if dst is None:
                continue
            if kind == 'reexport' and dst == 'umbrella':
                # A path-preserving alias of something the umbrella will own
                # (`machine::default_migrations`): it moves with the umbrella
                # at extraction rather than being an edge to remove.
                counts[(src_crate, dst)]['reexport'] += 1
                continue
            if kind == 'reexport':
                kind = 'code'
            if dst.startswith('?') or src_crate.startswith('?'):
                unknown[(src_crate, dst)] += 1
            if dst == src_crate:
                continue
            counts[(src_crate, dst)][kind] += 1
            if kind == 'doc':
                continue
            if want_vis and not dst.startswith('?'):
                for item in restricted_items(segs):
                    narrow.append((src_crate, dst, kind, f'src/{rel}:{line}', 'crate::' + item))
            allowed = dst in DEPS.get(src_crate, [])
            if kind == 'code' and not allowed:
                why = 'not in the target graph'
            elif kind == 'test' and src_crate in REACH.get(dst, set()):
                why = f'closes a cycle ({dst} depends on {src_crate})'
            else:
                continue
            counts[(src_crate, dst)]['bad-' + kind] += 1
            reported.append((src_crate, dst, kind, f'src/{rel}:{line}',
                             'crate::' + '::'.join(segs), why))

    if want_vis:
        for src_crate, dst, kind, at, item in sorted(set(narrow)):
            print(f'{src_crate} -> {dst}  [{kind}]  {at}  {item}  (narrower than pub)')
        print(f'  total: {len(set(narrow))} references to items narrower than `pub` '
              'from another crate')
        return 1 if strict and narrow else 0
    if want_list:
        for src_crate, dst, kind, at, path, why in sorted(reported):
            print(f'{src_crate} -> {dst}  [{kind}]  {at}  {path}  ({why})')
    if want_summary:
        if want_list and reported:
            print()
        print('Forbidden edges by crate pair (code = not in the DAG; '
              'test = a dev-dependency that would close a cycle):')
        print(f'  {"from":<14} {"to":<14} {"code":>6} {"test":>6}   (all refs: code/test/doc)')
        tot_c = tot_t = 0
        for (a, b), c in sorted(counts.items()):
            if not (c['bad-code'] or c['bad-test']):
                continue
            tot_c += c['bad-code']
            tot_t += c['bad-test']
            print(f'  {a:<14} {b:<14} {c["bad-code"]:>6} {c["bad-test"]:>6}'
                  f'   ({c["code"]}/{c["test"]}/{c["doc"]})')
        pairs = sum(1 for c in counts.values() if c['bad-code'] or c['bad-test'])
        print(f'  total: {tot_c} code and {tot_t} test references over {pairs} crate pairs')
        if unknown:
            print('Files or targets the crate map does not place:')
            for (a, b), n in sorted(unknown.items()):
                print(f'  {a} -> {b}: {n}')
    if strict and (reported or unknown):
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
