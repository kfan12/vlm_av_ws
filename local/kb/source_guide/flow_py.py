"""flow_py.py - the same data-flow facts as flow_cpp.py, for the Python nodes, from the ast module.

Calls are resolved by name: self.method() to the class's own method, self.attr.method() to the
class the attribute was constructed from in the class, f() and mod.f() to a function defined in
the file or imported from a sibling module. Variables are tracked per function by name,
ignoring order (an assignment anywhere in the body counts).
"""
import ast
import os

MUTATORS = {'append', 'extend', 'insert', 'pop', 'popleft', 'appendleft', 'clear', 'update', 'add', 'remove',
            'discard', 'setdefault', 'sort', 'reverse', 'put'}
TIMER_FNS = {'create_timer', 'create_wall_timer'}


def _parents(tree):
    par = {}
    for n in ast.walk(tree):
        for c in ast.iter_child_nodes(n):
            par[c] = n
    return par


def _self_attr(n):
    """self.x (possibly self.x.y[...]) -> 'x'"""
    while isinstance(n, (ast.Attribute, ast.Subscript)):
        if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == 'self':
            return n.attr
        n = n.value
    return None


def _root_name(n):
    while isinstance(n, (ast.Attribute, ast.Subscript, ast.Starred)):
        n = n.value
    return n.id if isinstance(n, ast.Name) else None


def _text(n):
    try:
        return ast.unparse(n)
    except Exception:  # noqa: BLE001
        return '?'


def _topic(n):
    if isinstance(n, ast.Constant) and isinstance(n.value, str):
        return n.value
    return '<' + _text(n)[:60] + '>'


def classes_of(tree):
    """Every class of a module with its qualified name: the module-level classes, and the classes
    defined inside a module-level function (a node class built inside the function that runs it).

    @param tree the module's ast
    @return [(qualified name, ClassDef)] in source order; a nested class is named function.Class
    """
    out = []
    for top in tree.body:
        if isinstance(top, ast.ClassDef):
            out.append((top.name, top))
        elif isinstance(top, (ast.FunctionDef, ast.AsyncFunctionDef)):
            out += [(f'{top.name}.{n.name}', n) for n in ast.walk(top) if isinstance(n, ast.ClassDef)]
    return out


def scan_files(paths, ws):
    """facts for every function of the given Python files"""
    trees = {}
    for p in paths:
        trees[p] = ast.parse(open(os.path.join(ws, p)).read())
    # module-level definitions per file and imports (sibling modules only)
    defs, imports, classes = {}, {}, {}
    for p, t in trees.items():
        d = {}
        for n in t.body:
            if isinstance(n, (ast.FunctionDef, ast.ClassDef)):
                d[n.name] = f'py:{p}:{n.name}'
        for q, c in classes_of(t):
            classes[f'py:{p}:{q}'] = {m.name: f'py:{p}:{q}.{m.name}' for m in c.body if isinstance(m, ast.FunctionDef)}
        defs[p] = d
    for p, t in trees.items():
        imp, d = {}, os.path.dirname(p)
        for n in ast.walk(t):
            if isinstance(n, ast.ImportFrom) and n.module:
                mod = n.module.split('.')[-1]
                sib = os.path.join(d, mod + '.py')
                if sib in trees:
                    for a in n.names:
                        if a.name in defs[sib]:
                            imp[a.asname or a.name] = defs[sib][a.name]
            elif isinstance(n, ast.ImportFrom) and n.level and not n.module:
                for a in n.names:
                    sib = os.path.join(d, a.name + '.py')
                    if sib in trees:
                        imp[a.asname or a.name] = ('module', sib)
            elif isinstance(n, ast.Import):
                for a in n.names:
                    sib = os.path.join(d, a.name.split('.')[-1] + '.py')
                    if sib in trees:
                        imp[a.asname or a.name.split('.')[-1]] = ('module', sib)
        imports[p] = imp

    fns = []
    for p, t in trees.items():
        par = _parents(t)
        scope = dict(defs[p])
        scope.update(imports[p])

        def resolve_class(name):
            v = scope.get(name)
            return v if isinstance(v, str) and v in classes else None

        for q, top in classes_of(t):
            # a class inside a function is called by its bare name there; a module-level name wins
            if '.' in q and top.name not in scope:
                scope[top.name] = f'py:{p}:{q}'
        for q, top in classes_of(t):
            cls = f'py:{p}:{q}'
            # attribute -> class it was built from, and publisher attribute -> topic
            attr_cls, publishers = {}, {}
            for n in ast.walk(top):
                if isinstance(n, ast.Assign) and isinstance(n.value, ast.Call):
                    for tg in n.targets:
                        a = _self_attr(tg) if isinstance(tg, ast.Attribute) else None
                        if not a:
                            continue
                        fn = n.value.func
                        if isinstance(fn, ast.Name) and resolve_class(fn.id):
                            attr_cls[a] = resolve_class(fn.id)
                if isinstance(n, ast.Assign):
                    call = n.value
                    if isinstance(call, ast.IfExp):
                        call = call.body
                    if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute) and call.func.attr == 'create_publisher':
                        for tg in n.targets:
                            a = _self_attr(tg)
                            if a and len(call.args) >= 2:
                                publishers[a] = {'topic': _topic(call.args[1]), 'type': _text(call.args[0])}
            for m in top.body:
                if isinstance(m, ast.FunctionDef):
                    fns += _fn_facts(p, m, f'{q}.{m.name}', cls, top.name, par, scope, classes, attr_cls, publishers)
        for top in t.body:
            if isinstance(top, ast.FunctionDef):
                fns += _fn_facts(p, top, top.name, None, None, par, scope, classes, {}, {})
    return fns


def _fn_facts(path, F, qual, cls, cls_name, par, scope, classes, attr_cls, publishers):
    params = [a.arg for a in F.args.args if a.arg != 'self'] + [a.arg for a in F.args.kwonlyargs]
    ann = {a.arg: _text(a.annotation) if a.annotation is not None else '' for a in F.args.args + F.args.kwonlyargs}
    usr = f'py:{path}:{qual}'
    nested = {id(x) for c in ast.walk(F) if isinstance(c, ast.ClassDef) for x in ast.walk(c)}
    body_nodes = [n for n in ast.walk(F) if n is not F and id(n) not in nested]
    lambdas = set()
    for n in body_nodes:
        if isinstance(n, (ast.Lambda, ast.FunctionDef)):
            for x in ast.walk(n):
                if x is not n:
                    lambdas.add(x)

    def resolve(call):
        fn = call.func
        if isinstance(fn, ast.Attribute) and isinstance(fn.value, ast.Name) and fn.value.id == 'self' and cls:
            return classes.get(cls, {}).get(fn.attr)
        if isinstance(fn, ast.Attribute) and _self_attr(fn.value) and isinstance(fn.value, ast.Attribute):
            c = attr_cls.get(fn.value.attr)
            return classes.get(c, {}).get(fn.attr) if c else None
        if isinstance(fn, ast.Name):
            v = scope.get(fn.id)
            if isinstance(v, str):
                return (classes[v].get('__init__') if v in classes else v)
        if isinstance(fn, ast.Attribute) and isinstance(fn.value, ast.Name):
            v = scope.get(fn.value.id)
            if isinstance(v, tuple):
                return f'py:{v[1]}:{fn.attr}'
        return None

    calls = [n for n in body_nodes if isinstance(n, ast.Call) and n not in lambdas and resolve(n)]
    calls.sort(key=lambda c: (c.lineno, c.col_offset))
    call_ix = {id(c): i for i, c in enumerate(calls)}
    pub_calls = {}
    pubs = []
    at = {}  # pin id (or pub:<attribute>) -> every line of this body where the pin acts

    def mark(key, line):
        if line not in at.setdefault(key, []):
            at[key].append(line)
    for n in body_nodes:
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == 'publish':
            a = _self_attr(n.func.value)
            if a:
                pub_calls[id(n)] = a
                pubs.append((a, n.lineno))
                mark(f'pub:{a}', n.lineno)
    for n in body_nodes:
        if n in lambdas:
            continue
        if isinstance(n, ast.Name) and n.id in params:
            mark(f'i:p:{n.id}', n.lineno)
        elif isinstance(n, ast.Return) and n.value is not None:
            mark('o:r', n.lineno)

    # local variable assignments (by name)
    assigns = {}  # name -> [value expr or ('ret', ix)]

    def add_target(tg, value):
        if isinstance(tg, ast.Name):
            assigns.setdefault(tg.id, []).append(value)
        elif isinstance(tg, (ast.Tuple, ast.List)):
            for e in tg.elts:
                add_target(e, value)
        elif isinstance(tg, (ast.Subscript, ast.Attribute)) and _root_name(tg) and _root_name(tg) != 'self':
            assigns.setdefault(_root_name(tg), []).append(value)

    for n in body_nodes:
        if n in lambdas:
            continue
        if isinstance(n, ast.Assign):
            for tg in n.targets:
                add_target(tg, n.value)
        elif isinstance(n, (ast.AugAssign, ast.AnnAssign)) and n.value is not None:
            add_target(n.target, n.value)
        elif isinstance(n, (ast.For, ast.comprehension)):
            add_target(n.target, n.iter)
        elif isinstance(n, ast.withitem) and n.optional_vars is not None:
            add_target(n.optional_vars, n.context_expr)
        elif isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr in MUTATORS:
            r = _root_name(n.func.value)
            if r and r != 'self':
                for a in n.args:
                    assigns.setdefault(r, []).append(a)

    def origins(e, seen):
        res = []
        stack = [e]
        while stack:
            n = stack.pop()
            if isinstance(n, ast.Lambda):
                continue
            if isinstance(n, ast.Call) and id(n) in call_ix:
                res.append({'k': 'ret', 'c': call_ix[id(n)]})
                continue
            a = _self_attr(n) if isinstance(n, ast.Attribute) else None
            if a:
                res.append({'k': 'state', 'n': a})
                continue
            if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load):
                if n.id in params:
                    res.append({'k': 'param', 'n': n.id})
                elif n.id in assigns and n.id not in seen:
                    seen.add(n.id)
                    for v in assigns[n.id]:
                        res += origins(v, seen)
                continue
            stack.extend(ast.iter_child_nodes(n))
        return res

    name_loads = {}
    for n in body_nodes:
        if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load) and n not in lambdas:
            name_loads.setdefault(n.id, []).append(n)

    def sinks_of_name(name, seen):
        if name in seen:
            return []
        seen.add(name)
        res = []
        for r in name_loads.get(name, []):
            res += sinks(r, seen)
        return res

    def target_sinks(tg, seen):
        a = _self_attr(tg)
        if a:
            return [{'k': 'state', 'n': a}]
        if isinstance(tg, ast.Name):
            return sinks_of_name(tg.id, seen)
        if isinstance(tg, (ast.Tuple, ast.List)):
            out = []
            for e in tg.elts:
                out += target_sinks(e, seen)
            return out
        r = _root_name(tg)
        return sinks_of_name(r, seen) if r else []

    def sinks(n, seen):
        cur = n
        for _ in range(60):
            p = par.get(cur)
            if p is None or p is F:
                return [{'k': 'use', 'l': n.lineno}]
            if isinstance(p, ast.Assign) and cur is p.value:
                out = []
                for tg in p.targets:
                    out += target_sinks(tg, seen)
                return out
            if isinstance(p, (ast.AugAssign, ast.AnnAssign)) and cur is p.value:
                return target_sinks(p.target, seen)
            if isinstance(p, ast.Return):
                return [{'k': 'ret'}]
            if isinstance(p, ast.Call):
                if id(p) in pub_calls and cur in p.args:
                    return [{'k': 'pub', 'f': pub_calls[id(p)]}]
                if id(p) in call_ix:
                    if cur in p.args:
                        return [{'k': 'arg', 'c': call_ix[id(p)], 'p': p.args.index(cur)}]
                    for kw in p.keywords:
                        if kw.value is cur:
                            return [{'k': 'arg', 'c': call_ix[id(p)], 'p': kw.arg}]
                    return [{'k': 'use', 'l': p.lineno}]
                if isinstance(p.func, ast.Attribute) and p.func.attr in MUTATORS and cur in p.args:
                    return target_sinks(p.func.value, seen)
            if isinstance(p, ast.keyword):
                cur = p
                continue
            if isinstance(p, (ast.For, ast.comprehension)) and cur is p.iter:
                return target_sinks(p.target, seen)
            if isinstance(p, (ast.If, ast.While, ast.Assert, ast.IfExp)) and cur is p.test:
                return [{'k': 'use', 'l': getattr(cur, 'lineno', n.lineno)}]
            if isinstance(p, (ast.stmt,)) and not isinstance(p, (ast.Assign, ast.AugAssign, ast.AnnAssign, ast.Return)):
                return [{'k': 'use', 'l': getattr(cur, 'lineno', n.lineno)}] if not isinstance(p, ast.Expr) else []
            cur = p
        return [{'k': 'use', 'l': n.lineno}]

    def dedupe(xs):
        out, keys = [], set()
        for x in xs:
            k = repr(sorted(x.items()))
            if k not in keys:
                keys.add(k)
                out.append(x)
        return out

    reads, writes = {}, {}
    for n in body_nodes:
        if n in lambdas or not isinstance(n, ast.Attribute):
            continue
        a = _self_attr(n)
        if not a or not (isinstance(n.value, ast.Name) and n.value.id == 'self'):
            continue
        # the outermost access node rooted in this attribute
        top = n
        while isinstance(par.get(top), (ast.Attribute, ast.Subscript)) and par[top].value is top:
            top = par[top]
        p = par.get(top)
        kind = 'r'
        if isinstance(top.ctx if hasattr(top, 'ctx') else None, (ast.Store, ast.Del)):
            kind = 'w'
        elif isinstance(p, ast.AugAssign) and p.target is top:
            kind = 'rw'
        elif isinstance(p, ast.Call) and p.func is top and isinstance(top, ast.Attribute) and top.attr in MUTATORS and top.value is not n.value:
            kind = 'rw'
        elif isinstance(top, ast.Attribute) and top is not n and isinstance(p, ast.Call) and p.func is top:
            # self.x.method(...): a project class's method changes it
            c = attr_cls.get(a)
            if top.attr in MUTATORS or (c and top.attr in classes.get(c, {})):
                kind = 'rw'
        if a in publishers or a in ('timer', 'node') or a.endswith(('_pub', '_sub', '_timer')) or a.startswith(('pub_', 'sub_')):
            continue
        if isinstance(p, ast.Call) and p.func is n:
            continue  # self.method(...), the class's own or rclpy Node's (get_clock, get_logger): a call, not state
        if a in classes.get(cls, {}) if cls else False:
            continue  # a bound method passed as a callback
        if 'r' in kind:
            reads.setdefault(a, n.lineno)
            mark(f'i:s:{a}', n.lineno)
        if 'w' in kind:
            writes.setdefault(a, n.lineno)
            mark(f'o:s:{a}', n.lineno)

    call_facts = []
    for c in calls:
        args = [{'p': i, 'o': dedupe(origins(a, set()))} for i, a in enumerate(c.args)]
        args += [{'p': kw.arg, 'o': dedupe(origins(kw.value, set()))} for kw in c.keywords if kw.arg]
        name = c.func.attr if isinstance(c.func, ast.Attribute) else c.func.id
        call_facts.append({'usr': resolve(c), 'name': name, 'l': c.lineno, 'args': args,
                           's': dedupe(sinks(c, set())), 'outs': []})

    callbacks = []
    for n in body_nodes:
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr in ({'create_subscription'} | TIMER_FNS):
            cb = None
            for a in n.args + [k.value for k in n.keywords]:
                if isinstance(a, ast.Attribute) and isinstance(a.value, ast.Name) and a.value.id == 'self' and cls \
                        and a.attr in classes.get(cls, {}):
                    cb = classes[cls][a.attr]
            if cb:
                sub = n.func.attr == 'create_subscription'
                callbacks.append({'kind': 'topic' if sub else 'timer', 'topic': _topic(n.args[1]) if sub and len(n.args) > 1 else None,
                                  'type': _text(n.args[0]) if sub and n.args else '', 'l': n.lineno, 'method': cb, 'lambda': None})

    ret = None
    for n in body_nodes:
        if isinstance(n, ast.Return) and n.value is not None and n not in lambdas:
            ret = _text(F.returns) if F.returns is not None else 'value'
            break
    return [{'usr': usr, 'file': path, 'line': F.lineno, 'start': F.lineno, 'end': F.end_lineno, 'name': qual,
             'cls': cls, 'cls_name': cls_name, 'ctor': F.name == '__init__',
             'params': [{'n': a, 't': ann.get(a, ''), 'w': False} for a in params], 'ret': ret,
             'reads': reads, 'writes': writes, 'param_written': [], 'pubs': pubs, 'calls': call_facts,
             'callbacks': callbacks, 'publishers': publishers if F.name == '__init__' else {},
             'at': {k: sorted(v) for k, v in at.items()}}]
