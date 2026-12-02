"""params.py - the calibration values of every node, for the source guide's parameter tables.

Three layers, applied in the order ROS applies them:
  1. the default in the code: every declare_parameter("name", default) call, with the member field it
     sets and the comment on its line;
  2. the parameter YAML files the launch passes, and
  3. the launch's own overrides (dicts in the Node's parameters list).
Layers 2 and 3 come from running the real launch files (av_stack.launch.py, urban_world.launch.py)
once per setup against stand-in launch modules that only record what each Node is given, so the
setup logic (which nodes run, which YAML, which override) is the launch file's own. Nodes the demo
starts by hand (the VLM chain) are listed in HAND_STARTED.

collect(nodes) returns ({node: {...}}, problems).
"""
import ast
import json
import os
import re
import sys
import types

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..', '..'))

# (setup, av_stack.launch.py arguments, the world start_course_demo.sh uses for it)
SETUPS = [
    ('vlm', {'aeb': 'false'}, 'urban_course'),
    ('aeb', {}, 'urban_course_roadblock'),
    ('lidar', {'aeb_sensor': 'lidar'}, 'urban_course_roadblock'),
    ('acc', {'aeb_sensor': 'lidar', 'acc': 'true'}, 'urban_course'),
    ('overtake', {'aeb_sensor': 'lidar', 'acc': 'true', 'overtake': 'true'}, 'urban_straight'),
]
# started by scripts/_course_demo_pane.sh in the vlm setup, outside the launch: {exe: parameter files}
HAND_STARTED = {
    'vlm': {
        'vlm_sign_node': [{'use_sim_time': True}],
        'sign_maneuver_node': ['src/vlm_planner_py/config/sign_maneuver_params.yaml', {'use_sim_time': True}],
    },
}
LAUNCHES = ['src/robot_bringup/launch/av_stack.launch.py', 'src/robot_bringup/launch/urban_world.launch.py']


# ---------------------------------------------------------------- layer 1: the code
def _call_args(text, i):
    """text[i] is just after 'declare_parameter(' ... the name; return the default's source (or None) and the end."""
    depth, j, start, quote = 0, i, None, None
    while j < len(text):
        c = text[j]
        if quote:
            if c == '\\':
                j += 2
                continue
            if c == quote:
                quote = None
        elif c in '"\'':
            quote = c
        elif c in '([{':
            depth += 1
        elif c in ')]}':
            if depth == 0:
                return (text[start:j].strip() if start is not None else None), j
            depth -= 1
        elif c == ',' and depth == 0 and start is None:
            start = j + 1
        j += 1
    return None, j


CPP_DECL = re.compile(r'declare_parameter\s*(?:<[^>]*>)?\s*\(\s*"([^"]+)"')


def _cpp(path, rel):
    text = open(path, encoding='utf-8').read()
    out = []
    for m in CPP_DECL.finditer(text):
        default, end = _call_args(text, m.end())
        line = text.count('\n', 0, m.start()) + 1
        # what the value is assigned to: the statement text before the call
        stmt_start = max(text.rfind(c, 0, m.start()) for c in ';{}') + 1
        before = text[stmt_start:m.start()]
        fm = re.search(r'([A-Za-z_]\w*)((?:(?:\.|->)\w+)*)\s*=\s*(?:[\w:<>]+\s*\(\s*)?$', before.replace('\n', ' '))
        field = fm.group(1) if fm else None
        member = bool(field and (field.endswith('_') or field == 'this'))
        eol = text.find('\n', end)
        cm = re.search(r'//\s?(.*)$', text[end:eol if eol >= 0 else len(text)])
        out.append({'n': m.group(1), 'def': default, 'f': rel, 'l': line,
                    'field': field if member else None, 'local': None if member else field,
                    'note': cm.group(1).strip() if cm else ''})
    return out


def _py(path, rel):
    src = open(path, encoding='utf-8').read()
    lines = src.split('\n')
    tree = ast.parse(src)
    parent = {}
    for n in ast.walk(tree):
        for c in ast.iter_child_nodes(n):
            parent[c] = n
    aliases = {'declare_parameter'}
    for n in ast.walk(tree):   # p = self.declare_parameter
        if isinstance(n, ast.Assign) and isinstance(n.value, ast.Attribute) and n.value.attr == 'declare_parameter':
            aliases |= {t.id for t in n.targets if isinstance(t, ast.Name)}
    out = []
    for n in ast.walk(tree):
        if not isinstance(n, ast.Call) or not n.args or not isinstance(n.args[0], ast.Constant):
            continue
        fn = n.func.attr if isinstance(n.func, ast.Attribute) else n.func.id if isinstance(n.func, ast.Name) else None
        if fn not in aliases or (isinstance(n.func, ast.Name) and fn == 'declare_parameter'):
            continue
        default = ast.get_source_segment(src, n.args[1]) if len(n.args) > 1 else None
        p = parent.get(n)
        while p is not None and not isinstance(p, (ast.Assign, ast.stmt)):
            p = parent.get(p)
        field = local = None
        if isinstance(p, ast.Assign) and p.targets:
            t = p.targets[0]
            if isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name) and t.value.id == 'self':
                field = t.attr
            elif isinstance(t, ast.Name):
                local = t.id
        end = (p or n).end_lineno
        cm = re.search(r'#\s?(.*)$', lines[end - 1])
        out.append({'n': n.args[0].value, 'def': default, 'f': rel, 'l': n.lineno, 'field': field,
                    'local': local, 'note': cm.group(1).strip() if cm and '"' not in cm.group(0) else ''})
    return out


def declared(files):
    out = []
    for rel in files:
        path = os.path.join(WS, rel)
        if rel.endswith('.py'):
            out += _py(path, rel)
        elif rel.endswith(('.cpp', '.hpp', '.h')):
            out += _cpp(path, rel)
    return out


def literal(src):
    """The value of a default's source text when it is a plain literal, else the text itself."""
    if src is None:
        return None
    t = src.strip()
    t = re.sub(r'^std::string\s*\(\s*(".*")\s*\)$', r'\1', t)
    t = re.sub(r'^std::vector<[^>]*>\s*\{(.*)\}$', r'[\1]', t)
    t = re.sub(r'(?<=\d)[fF]$', '', t)
    t = {'true': 'True', 'false': 'False'}.get(t, t)
    try:
        return ast.literal_eval(t)
    except (ValueError, SyntaxError):
        return src.strip()


# ---------------------------------------------------------------- layers 2 and 3: the launch files
class _Stub:
    """Stands in for every launch class: keeps its arguments, does nothing."""
    def __init__(self, *a, **k):
        self.a, self.k = a, k

    def __call__(self, *a, **k):
        return _Stub(*a, **k)

    def __getattr__(self, name):
        return _Stub()


class _Node(_Stub):
    pass


class _Arg(_Stub):
    pass


def _stub_modules():
    def share(pkg):
        return os.path.join(WS, 'src', pkg)
    mods = {
        'launch': {'LaunchDescription': _Stub},
        'launch.actions': {'DeclareLaunchArgument': _Arg, 'IncludeLaunchDescription': _Stub, 'OpaqueFunction': _Stub,
                           'TimerAction': _Stub, 'ExecuteProcess': _Stub, 'GroupAction': _Stub},
        'launch.conditions': {'IfCondition': _Stub, 'UnlessCondition': _Stub},
        'launch.substitutions': {'LaunchConfiguration': _Stub, 'Command': _Stub, 'PathJoinSubstitution': _Stub},
        'launch.launch_description_sources': {'PythonLaunchDescriptionSource': _Stub},
        'launch_ros.actions': {'Node': _Node},
        'launch_ros.parameter_descriptions': {'ParameterValue': _Stub},
        'ament_index_python.packages': {'get_package_share_directory': share},
    }
    saved = {}
    for name, attrs in mods.items():
        saved[name] = sys.modules.get(name)
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
    for pkg in ('launch_ros', 'ament_index_python'):
        saved.setdefault(pkg, sys.modules.get(pkg))
        sys.modules[pkg] = types.ModuleType(pkg)
    return saved


def _nodes_in(obj, out):
    if isinstance(obj, _Node):
        out.append(obj)
    if isinstance(obj, _Stub):
        for x in list(obj.a) + list(obj.k.values()):
            _nodes_in(x, out)
    elif isinstance(obj, (list, tuple)):
        for x in obj:
            _nodes_in(x, out)
    return out


def _run_launch(rel, overrides):
    """Every Node the launch file's setup() returns for these arguments: [(executable, name, parameters)]."""
    saved = _stub_modules()
    try:
        ns = {'__name__': 'launch_scan', '__file__': os.path.join(WS, rel)}
        exec(compile(open(os.path.join(WS, rel)).read(), rel, 'exec'), ns)
        args = {}
        for a in _nodes_in_args(ns['generate_launch_description']()):
            args[a.a[0]] = a.k.get('default_value', '')
        args.update(overrides)
        if '_setup_rviz_config' in ns:
            ns['_setup_rviz_config'] = lambda *a, **k: ''   # writes a temp file; not a parameter
        ctx = types.SimpleNamespace(launch_configurations=args)
        nodes = _nodes_in(ns['setup'](ctx), [])
    finally:
        for name, m in saved.items():
            if m is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = m
    return [(n.k.get('executable'), n.k.get('name') or n.k.get('executable'), n.k.get('parameters') or []) for n in nodes]


def _nodes_in_args(ld):
    out = []

    def walk(o):
        if isinstance(o, _Arg):
            out.append(o)
        if isinstance(o, _Stub):
            for x in list(o.a) + list(o.k.values()):
                walk(x)
        elif isinstance(o, (list, tuple)):
            for x in o:
                walk(x)
    walk(ld)
    return out


def _flatten(d, pre=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(_flatten(v, f'{pre}{k}.'))
        else:
            out[f'{pre}{k}'] = v
    return out


def _yaml_params(path, node_name):
    data = yaml.safe_load(open(path)) or {}
    out = {}
    for key, body in data.items():
        k = key.lstrip('/')
        if k in ('**', node_name) or (k.endswith('*') and node_name.startswith(k.rstrip('*'))):
            out.update(_flatten((body or {}).get('ros__parameters', {})))
    return out


def launched():
    """{setup: {executable: {'name', 'layers': [(source, {param: value})]}}}"""
    out = {}
    for setup, args, world in SETUPS:
        per = {}
        runs = _run_launch(LAUNCHES[0], {**args, 'world': world, 'rviz': 'false'})
        lidar = 'true' if args.get('aeb_sensor') == 'lidar' else 'false'
        runs += _run_launch(LAUNCHES[1], {'world': world, 'lidar': lidar, 'rviz': 'false', 'gz_gui': 'false'})
        for exe, name, plist in runs:
            per[exe] = {'name': name, 'params': plist}
        for exe, plist in HAND_STARTED.get(setup, {}).items():
            per[exe] = {'name': exe, 'params': plist, 'hand': True}
        for exe, r in per.items():
            layers = []
            for p in r['params']:
                if isinstance(p, str):
                    rel = os.path.relpath(p if os.path.isabs(p) else os.path.join(WS, p), WS)
                    if not rel.endswith(('.yaml', '.yml')) or not os.path.exists(os.path.join(WS, rel)):
                        continue
                    layers.append((rel, _yaml_params(os.path.join(WS, rel), r['name'])))
                elif isinstance(p, dict):
                    vals = {k: (os.path.relpath(v, WS) if isinstance(v, str) and v.startswith(WS) else v)
                            for k, v in p.items() if not isinstance(v, _Stub)}
                    layers.append(('launch' if not r.get('hand') else 'demo script', vals))
            r['layers'] = layers
        out[setup] = per
    return out


# ---------------------------------------------------------------- hand-synced copies
def sync_rules():
    """{(file, param): (rule name, owner file, owner value)} for every copy a sync rule checks."""
    path = os.path.join(WS, 'tools', 'avkit', 'param_sync_rules.yaml')
    if not os.path.exists(path):
        return {}
    out = {}
    for r in yaml.safe_load(open(path)).get('rules', []):
        own = r['owner']
        try:
            m = re.search(own['regex'], open(os.path.join(WS, own['file'])).read(), re.M)
            val = m.group(1) if m else None
        except OSError:
            val = None
        for c in r.get('copies', []):
            for name in re.findall(r'(?:\^\\s\*|declare_parameter\\\(")(\w+)', c['regex']):
                out[(c['file'], name)] = (r['name'], own['file'], val, r.get('scale', 1))
    return out


# ---------------------------------------------------------------- merge
def _show(v):
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, str):
        return v if not v.startswith(('"', "'")) else v
    if isinstance(v, (list, tuple)):
        return '[' + ', '.join(_show(x) for x in v) + ']'
    return repr(v) if isinstance(v, float) else str(v)


def _same(a, b):
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool) and not isinstance(b, bool):
        return abs(a - b) < 1e-12
    return a == b


def collect(nodes):
    """nodes: {node: {'files': [...]}} as extract.py wrote them."""
    problems = []
    try:
        runs = launched()
    except Exception as e:  # a launch file the stand-ins cannot run: code defaults only
        runs = {s: {} for s, _, _ in SETUPS}
        problems.append(f'params: could not run the launch files ({type(e).__name__}: {e})')
    sync = sync_rules()
    out = {}
    for node, r in nodes.items():
        decl = declared(r['files'])
        by_name = {}
        for d in decl:
            by_name.setdefault(d['n'], d)   # first declaration wins, as in ROS
        setups = [s for s, _, _ in SETUPS if node in runs.get(s, {})]
        rows = []
        for name, d in by_name.items():
            dv = literal(d['def'])
            vals = {}
            for s in setups:
                v, src = dv, 'code'
                for source, layer in runs[s][node]['layers']:
                    if name in layer:
                        v, src = layer[name], source
                vals[s] = [_show(v), src, not _same(v, dv)]
            row = {'n': name, 'def': _show(dv) if d['def'] is not None else '(none)', 'f': d['f'], 'l': d['l'],
                   'field': d['field'], 'local': d['local'], 'note': d['note'], 'v': vals}
            for (sf, sp), (rule, of, ov, scale) in sync.items():
                if sp == name and (sf == d['f'] or any(sf == src for s in setups for src, _ in runs[s][node]['layers'])):
                    row['sync'] = {'rule': rule, 'owner': of, 'value': ov, 'scale': scale}
            rows.append(row)
        # a YAML or launch key the node never declares is silently ignored by ROS: report it
        for s in setups:
            for source, layer in runs[s][node]['layers']:
                for k in layer:
                    if k not in by_name and k != 'use_sim_time':
                        msg = f'params: {node} is given {k} by {source} but never declares it'
                        if msg not in problems:
                            problems.append(msg)
        out[node] = {'setups': setups, 'hand': [s for s in setups if runs[s][node].get('hand')],
                     'files': sorted({src for s in setups for src, _ in runs[s][node]['layers'] if src.endswith(('.yaml', '.yml'))}),
                     'params': rows}
    return out, problems


if __name__ == '__main__':
    src = json.load(open(os.path.join(HERE, 'extracted.json')))
    res, probs = collect(src['nodes'])
    for node, r in res.items():
        print(f"{node}: {len(r['params'])} params, setups {r['setups']}, files {r['files']}")
    print('\n'.join(probs) or 'no problems')
