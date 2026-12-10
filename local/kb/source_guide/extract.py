"""extract.py - per node: its source files (CMake sources + project headers it includes),
each file's header comment, and every function/method with line, signature and the comment above it."""
import ast
import json
import os
import re
import sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cpp_scan  # noqa: E402  (after the path setup above)
import docparse  # noqa: E402
from flow_py import classes_of  # noqa: E402

WS = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
os.chdir(WS)

NODES = {
    # Only what the node scan (kb_index.scan(), below) cannot find: programs with no ROS node.
    # Every node the scan finds joins automatically; do not list it here as well.
    # node: (package, [entry sources]); None = the add_executable() sources of that name
    'mpc_closed_loop_sim': ('av_behavior_cpp', None),  # offline MPC simulator, plain main()
}


def cmake_sources(pkg, exe):
    txt = open(f'src/{pkg}/CMakeLists.txt').read()
    m = re.search(r'add_executable\(\s*' + exe + r'\b(.*?)\)', txt, re.S)
    return [f'src/{pkg}/' + s for s in m.group(1).split() if s.endswith(('.cpp', '.hpp'))]


INC_DIRS = ['src/av_common_cpp/include'] + [f'src/{p}/include' for p in os.listdir('src') if os.path.isdir(f'src/{p}/include')]


def resolve_include(name, from_file):
    cand = [os.path.join(os.path.dirname(from_file), name)] + [os.path.join(d, name) for d in INC_DIRS]
    for c in cand:
        if os.path.exists(c):
            return os.path.normpath(c)
    return None


def cpp_closure(entries):
    seen, order = set(), []
    stack = list(entries)
    while stack:
        f = stack.pop(0)
        if f in seen:
            continue
        seen.add(f)
        order.append(f)
        for name in re.findall(r'#include\s*[<"]([^>"]+)[>"]', open(f).read()):
            r = resolve_include(name, f)
            if r:
                stack.append(r)
    return order


def py_closure(entries):
    seen, order, stack = set(), [], list(entries)
    while stack:
        f = stack.pop(0)
        if f in seen:
            continue
        seen.add(f)
        order.append(f)
        d = os.path.dirname(f)
        for m in re.finditer(r'^\s*(?:from\s+(?:\.|vlm_planner_py\.)?(\w+)\s+import|import\s+(\w+))', open(f).read(), re.M):
            mod = m.group(1) or m.group(2)
            c = os.path.join(d, mod + '.py')
            if os.path.exists(c) and c != f:
                stack.append(c)
    return order


def file_header(lines, py=False):
    out = []
    if py:
        return ''
    for ln in lines[:40]:
        s = ln.strip()
        if s.startswith('#') or not s:
            if out and not s:
                break
            continue
        if s.startswith(('//', '/*', '*')):
            s = re.sub(r'^(///?|/\*+|\*+/?)\s?', '', s).rstrip('*/ ').strip()
            out.append(s)
        else:
            break
    return ' '.join(x for x in out if x)


def py_functions(path):
    src = open(path).read()
    tree = ast.parse(src)
    out = []

    lines = src.split('\n')

    def doc(n):
        """The docstring, else the # comment right above the def, split by docparse."""
        d = ast.get_docstring(n)
        if d:
            return docparse.parse(d.split('\n'), py_doc=True)
        j, c = n.lineno - 2, []
        while j >= 0 and lines[j].strip().startswith('#'):
            s = lines[j].strip()[1:]
            c.insert(0, s[1:] if s.startswith(' ') else s)
            j -= 1
        return docparse.parse(c)

    def args(n):
        return ', '.join(a.arg for a in n.args.args)

    def cls(q, n):
        out.append({'kind': 'class', 'name': q, 'line': n.lineno, 'end': n.end_lineno, 'sig': f'class {n.name}', **doc(n)})
        for m in n.body:
            if isinstance(m, (ast.FunctionDef, ast.AsyncFunctionDef)):
                out.append({'kind': 'fn', 'name': f'{q}.{m.name}', 'line': m.lineno, 'end': m.end_lineno, 'sig': f'def {m.name}({args(m)})', **doc(m)})

    # module-level classes and functions, and after each function the classes defined inside it
    # (classes_of, shared with flow_py.py so the listed items and the function blocks agree)
    nested = {}
    for q, c in classes_of(tree):
        if '.' in q:
            nested.setdefault(q.split('.', 1)[0], []).append((q, c))
    for n in tree.body:
        if isinstance(n, ast.ClassDef):
            cls(n.name, n)
        elif isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)):
            out.append({'kind': 'fn', 'name': n.name, 'line': n.lineno, 'end': n.end_lineno, 'sig': f'def {n.name}({args(n)})', **doc(n)})
            for q, c in nested.get(n.name, []):
                cls(q, c)
    return out, (ast.get_docstring(tree) or '').strip()


# every other node the code scan finds joins automatically (entry = its CMake sources or its file),
# so a new node appears in the guide without editing this file
sys.path.insert(0, os.path.join(WS, 'tools', 'avkit'))
import kb_index  # noqa: E402
SKIP = {'_course_demo_watch', 'record_aeb_scenario', 'record_av_lap', 'sensor_rates', 'pitch_check', 'aeb_test_driver'}
for name, c in kb_index.scan().items():
    if name in NODES or name in SKIP:
        continue
    pkg, src = c['package'], c['source']
    entries = [src]
    if src.endswith('.cpp') and os.path.exists(f'src/{pkg}/CMakeLists.txt'):
        exe = os.path.splitext(os.path.basename(src))[0]
        if re.search(r'add_executable\(\s*' + re.escape(name) + r'\s', open(f'src/{pkg}/CMakeLists.txt').read()):
            exe = name
        try:
            entries = cmake_sources(pkg, exe) or [src]
        except AttributeError:
            entries = [src]
    NODES[name] = (pkg, entries)

result = {}
files = {}
for node, (pkg, entries) in NODES.items():
    if entries is None:
        exe = node
        entries = cmake_sources(pkg, exe)
    if entries[0].endswith('.py'):
        flist = py_closure(entries)
    else:
        flist = cpp_closure(entries)
    result[node] = {'package': pkg, 'files': flist}
    for f in flist:
        if f in files:
            continue
        lines = open(f).read().split('\n')
        if f.endswith('.py'):
            fns, hdr = py_functions(f)
        else:
            fns, hdr = cpp_scan.scan(f), file_header(lines)
        files[f] = {'loc': len(lines), 'header': hdr, 'items': fns}

json.dump({'nodes': result, 'files': files}, open(os.path.join(HERE, 'extracted.json'), 'w'), indent=1)
print('extracted', len(result), 'nodes,', len(files), 'files')
