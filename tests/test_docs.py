"""Documentation matches the code.

* ``ros2 run`` / ``ros2 launch`` commands for this repository's packages name an executable or a
  launch file that exists;
* relative Markdown links point at existing files;
* a parameter documented for a block (a ``| `name` |`` row of a table whose header says
  "Parameter", or a ``* `name``` bullet under a heading that says "Parameter") is declared by one
  of the nodes that README starts (``ros2 run`` / ``ros2 launch``) or names (``*_node``).
"""
import ast
import pathlib
import re

import pytest

REPO = pathlib.Path(__file__).resolve().parent.parent
SRC = REPO / 'src'
DOCS = sorted(p for p in REPO.rglob('*.md')
              if not {'.git', 'node_modules', 'build', 'install', 'log', '.pio'} & set(p.relative_to(REPO).parts))
PACKAGES = {p.name for p in SRC.iterdir() if (p / 'package.xml').exists()}


def _executables():
    """{package: {executable: node name}}; the node name is the module (Python) or file stem."""
    out = {}
    for pkg in PACKAGES:
        exes = out.setdefault(pkg, {})
        setup = SRC / pkg / 'setup.py'
        if setup.exists():
            for exe, mod in re.findall(r"['\"]\s*([\w-]+)\s*=\s*[\w.]+\.(\w+):\w+", setup.read_text()):
                exes[exe] = mod
        cmake = SRC / pkg / 'CMakeLists.txt'
        if cmake.exists():
            m = re.search(r'set\(NODES([^)]*)\)', cmake.read_text())
            for exe in (m.group(1).split() if m else ()):
                exes[exe] = exe
    return out


EXECUTABLES = _executables()
LAUNCH_FILES = {pkg: {p.name: p for p in (SRC / pkg / 'launch').glob('*.py')}
                for pkg in PACKAGES if (SRC / pkg / 'launch').exists()}


NO_DEFAULT = object()   # default is not a literal (computed, a constant, ...): not compared


def _literal(node):
    try:
        return ast.literal_eval(node)
    except (ValueError, TypeError, SyntaxError, MemoryError, RecursionError):
        return NO_DEFAULT


def _declared_python(path):
    """{name: default} of the parameters a node module declares."""
    tree = ast.parse(path.read_text())
    params = {}
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute):
            if n.func.attr == 'declare_parameter' and n.args and isinstance(n.args[0], ast.Constant):
                params[n.args[0].value] = _literal(n.args[1]) if len(n.args) > 1 else NO_DEFAULT
            elif n.func.attr == 'declare_parameters':
                for e in ast.walk(n):
                    if isinstance(e, ast.Tuple) and e.elts and isinstance(e.elts[0], ast.Constant):
                        params[e.elts[0].value] = _literal(e.elts[1]) if len(e.elts) > 1 else NO_DEFAULT
        # helpers that declare a shared set (xpi_llm.llm_params)
        if isinstance(n, ast.ImportFrom) and n.module and n.module.endswith('llm_params'):
            text = (SRC / 'xpi_llm/xpi_llm/llm_params.py').read_text()
            for name in re.findall(r"^\s*'(\w+)':", text, re.M):
                params.setdefault(name, NO_DEFAULT)
    return params


def _declared(node):
    """Parameters declared by a node (module name or C++ node stem), None if unknown."""
    for path in SRC.glob(f'*/*/{node}.py'):
        return _declared_python(path)
    cpp = SRC / 'xpi_realtime' / 'src' / f'{node}.cpp'
    if cpp.exists():
        text = cpp.read_text()
        if 'StepperNodeBase' in text:
            text += (cpp.parent / 'stepper_node_base.cpp').read_text()
        return {name: NO_DEFAULT for name in re.findall(r'declare_\w+\(\s*\*this\s*,\s*"(\w+)"', text)}
    return None


def _commands(text):
    for m in re.finditer(r'ros2 run\s+(xpi_\w+)\s+([\w-]+)', text):
        yield 'run', m.group(1), m.group(2)
    for m in re.finditer(r'ros2 launch\s+(xpi_\w+)\s+([\w.-]+\.launch\.py)', text):
        yield 'launch', m.group(1), m.group(2)


def _started_nodes(text):
    nodes = set()
    for kind, pkg, name in _commands(text):
        if kind == 'run' and name in EXECUTABLES.get(pkg, {}):
            nodes.add(EXECUTABLES[pkg][name])
        elif kind == 'launch' and name in LAUNCH_FILES.get(pkg, {}):
            launch = LAUNCH_FILES[pkg][name].read_text()
            for p, exe in re.findall(r"package\s*=\s*['\"](\w+)['\"],\s*executable\s*=\s*['\"]([\w-]+)['\"]", launch):
                nodes.add(EXECUTABLES.get(p, {}).get(exe, exe))
    # nodes named in the text (``bme280_node``), for READMEs without a command
    known = {mod for exes in EXECUTABLES.values() for mod in exes.values()}
    nodes |= set(re.findall(r'\b(\w+_node)\b', text)) & known
    return nodes


def _launch_defaults(text):
    """{argument: [default]} of the launch files the text starts: a README may document those."""
    out = {}
    for kind, pkg, name in _commands(text):
        if kind == 'launch' and name in LAUNCH_FILES.get(pkg, {}):
            launch = LAUNCH_FILES[pkg][name].read_text()
            for arg, default in re.findall(
                    r"DeclareLaunchArgument\(\s*['\"](\w+)['\"],\s*default_value\s*=\s*['\"]([^'\"]*)['\"]", launch):
                try:
                    value = ast.literal_eval(default)
                except (ValueError, SyntaxError):
                    value = default                     # a plain string ('----', '127.0.0.1')
                out.setdefault(arg, []).append({'true': True, 'false': False}.get(default.lower(), value))
    return out


def _documented_parameters(text):
    """{name: documented default or None} from parameter tables and parameter sections.

    A table counts when its first header cell says "Parameter"; its default is the column whose
    header says "Default". A section counts when its heading says "Parameter" (not "JSON");
    its top-level bullets read ``* `name` (type, default: `value`)``.
    """
    params, in_section, header = {}, False, None
    for line in text.splitlines():
        if line.startswith('#'):
            low = line.lower()
            in_section = 'param' in low and 'json' not in low
            header = None
            continue
        if line.lstrip().startswith('|'):
            cells = [c.strip() for c in line.strip().strip('|').split('|')]
            if 'param' in cells[0].lower():
                header = [c.lower() for c in cells]
                continue
            m = re.fullmatch(r'`([a-z][a-z0-9_]*)`', cells[0])   # ROS parameter names are lower case
            if header and m:
                col = next((i for i, h in enumerate(header) if 'default' in h), None)
                params[m.group(1)] = cells[col] if col is not None and col < len(cells) else None
            continue
        header = None
        m = re.match(r'[*-]\s+`([a-z][a-z0-9_]*)`(.*)', line)
        if in_section and m:
            d = re.search(r'default:?\s*([^)]*)\)', m.group(2))
            params[m.group(1)] = d.group(1).strip() if d else None
    return params


def _same_default(doc, code):
    """Does the documented default (Markdown text) say the declared Python value?"""
    if code is NO_DEFAULT or doc is None:
        return True
    text = doc.strip().strip('`').strip()
    if not text or text.lower() in ('none', '-', '—', 'n/a') or text.startswith('*'):   # *prose*
        return True
    m = re.fullmatch(r'`([^`]*)`.*', doc.strip())   # `value` followed by a note
    if m:
        text = m.group(1)
    if isinstance(code, bool):
        return text.lower() in (str(code).lower(), str(int(code)))
    if isinstance(code, (int, float)):
        try:
            value = float(int(text, 0)) if re.fullmatch(r'-?0[xX][0-9a-fA-F]+', text) else float(text)
        except ValueError:
            return True                                   # prose ("10 Hz", "auto"): not compared
        return abs(value - code) <= 1e-9 * max(1.0, abs(code))
    if isinstance(code, str):
        return text.strip('"\'') == code or (code == '' and text in ('""', "''", 'empty'))
    return True                                           # lists: not compared


def _id(p):
    return str(p.relative_to(REPO))


@pytest.mark.parametrize('doc', DOCS, ids=_id)
def test_commands_exist(doc):
    bad = []
    for kind, pkg, name in _commands(doc.read_text(errors='ignore')):
        if pkg not in PACKAGES:
            bad.append(f'{kind} {pkg} {name}: no such package')
        elif kind == 'run' and name not in EXECUTABLES[pkg]:
            bad.append(f'ros2 run {pkg} {name}: no such executable')
        elif kind == 'launch' and name not in LAUNCH_FILES.get(pkg, {}):
            bad.append(f'ros2 launch {pkg} {name}: no such launch file')
    assert not bad, '; '.join(sorted(set(bad)))


@pytest.mark.parametrize('doc', DOCS, ids=_id)
def test_relative_links_exist(doc):
    text = re.sub(r'```.*?```', '', doc.read_text(errors='ignore'), flags=re.S)
    bad = [t for t in re.findall(r'\]\(([^)#\s]+)(?:#[^)]*)?\)', text)
           if not re.match(r'[a-z]+:', t) and not (doc.parent / t).exists()]
    assert not bad, f'broken links: {bad}'


@pytest.mark.parametrize('doc', [d for d in DOCS if d.name == 'README.md'], ids=_id)
def test_documented_parameters_exist(doc):
    text = doc.read_text(errors='ignore')
    nodes = {n: _declared(n) for n in _started_nodes(text)}
    nodes = {n: p for n, p in nodes.items() if p is not None}
    if not nodes:
        pytest.skip('starts no node of this repository')
    declared = {}                                   # name -> defaults in the nodes declaring it
    for params in nodes.values():
        for name, default in params.items():
            declared.setdefault(name, []).append(default)
    documented = _documented_parameters(text)
    unknown = sorted(set(documented) - set(declared))
    assert not unknown, f'documented but not declared by {sorted(nodes)}: {unknown}'
    # with several nodes in one README the parameter is right if one of them has that default
    # ...or the default of the launch argument of that name, when the README starts the launch file
    accepted = {name: declared[name] + _launch_defaults(text).get(name, []) for name in declared}
    wrong = [f'{name}: README {documented[name]}, code {" / ".join(map(repr, accepted[name]))}'
             for name in sorted(documented)
             if not any(_same_default(documented[name], d) for d in accepted[name])]
    assert not wrong, 'defaults differ: ' + '; '.join(wrong)


def _helper_sources(path, text):
    """Modules of the node's own package it imports (``from xpi_sensors.thermal_image import``,
    ``from xpi_sensors import presence``): topics created by shared helpers count too."""
    pkg = path.parent.name
    names = re.findall(rf'^from {pkg}\.(\w+) import', text, re.M)
    for group in re.findall(rf'^from {pkg} import ([\w, ]+)', text, re.M):
        names += [n.strip() for n in group.split(',')]
    out = []
    for name in dict.fromkeys(names):
        helper = path.parent / f'{name}.py'
        if helper.exists() and not name.endswith('_node'):
            out.append(helper.read_text())
    return out


def _node_source(node):
    for path in SRC.glob(f'*/*/{node}.py'):
        text = path.read_text()
        return '\n'.join([text] + _helper_sources(path, text))
    cpp = SRC / 'xpi_realtime' / 'src' / f'{node}.cpp'
    if cpp.exists():
        return cpp.read_text() + (cpp.parent / 'stepper_node_base.cpp').read_text() \
            if 'StepperNodeBase' in cpp.read_text() else cpp.read_text()
    return None


TOPIC_RE = re.compile(r'~/[\w/]+|/?\w+(?:/\w+)+|\w+')


def _code_topics(source):
    """Topic name patterns of a node: its string constants and f-strings (``f'~/{name}/cmd'``)."""
    try:
        tree = ast.parse(source)
    except SyntaxError:                                 # C++
        lits = re.findall(r'"(~/[\w/]+|/\w+(?:/\w+)*|\w+(?:/\w+)+)"', source)   # "/diagnostics" too
        return [re.compile(re.escape(lit.lstrip('~').lstrip('/'))) for lit in lits]
    pats = []
    for n in ast.walk(tree):
        if isinstance(n, ast.Constant) and isinstance(n.value, str) and TOPIC_RE.fullmatch(n.value):
            pats.append(re.escape(n.value.lstrip('~').lstrip('/')))
        elif isinstance(n, ast.JoinedStr):
            raw = [v.value if isinstance(v, ast.Constant) else None for v in n.values]
            if raw and isinstance(raw[0], str):
                raw[0] = raw[0].lstrip('~').lstrip('/')
            if any(isinstance(v, str) and '/' in v for v in raw) or (
                    isinstance(n.values[0], ast.Constant) and n.values[0].value.startswith(('~/', '/'))):
                pats.append(''.join(re.escape(v) if isinstance(v, str) else r'\w+' for v in raw))
    return [re.compile(p) for p in pats]


def _documented_topics(text):
    """Backticked topic names from topic sections (headings: Topic, Publish, Subscri, Interface)."""
    topics, in_section = set(), False
    for line in text.splitlines():
        if line.startswith('#'):
            in_section = bool(re.search(r'topic|publish|subscri|interface', line, re.I))
            continue
        if not in_section:
            continue
        m = re.match(r'\s*(?:\|\s*|[*-]\s+|\d+\.\s+)\**`([~/][\w/<>]+|\w+(?:/[\w<>]+)+)`', line)
        if m and not m.group(1).startswith(('/dev/', '/sys/', '/tmp/', '/etc/')):
            topics.add(m.group(1))
    return topics


@pytest.mark.parametrize('doc', [d for d in DOCS if d.name == 'README.md'], ids=_id)
def test_documented_topics_exist(doc):
    """A topic in a README's topic table or list is used by one of its nodes (any namespace)."""
    text = doc.read_text(errors='ignore')
    sources = [s for s in (_node_source(n) for n in _started_nodes(text)) if s]
    if not sources:
        pytest.skip('starts no node of this repository')
    pats = [p for s in sources for p in _code_topics(s)]
    missing = []
    for topic in sorted(_documented_topics(text)):
        name = re.sub(r'<\w+>', '0', topic.lstrip('~').lstrip('/'))      # `~/pixel_<ID>` -> pixel_0
        parts = name.split('/')
        # `~/x` must be ~/x; `/node/x` or `/ns/node/x` may be the node's ~/x
        skips = [0] if topic.startswith('~') else range(min(3, len(parts)))
        if not any(p.fullmatch('/'.join(parts[i:])) for p in pats for i in skips):
            missing.append(topic)
    assert not missing, f'documented topics not in {sorted(_started_nodes(text))}: {missing}'
