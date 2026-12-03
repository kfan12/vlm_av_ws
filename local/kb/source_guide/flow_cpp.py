"""flow_cpp.py - data-flow facts for every C++ function, read from the clang AST (libclang).

For each function defined under src/ it records its parameters and return type, the member
fields it reads and writes, the topics it publishes or is subscribed to, and every call to
another project function with where each argument comes from (origins) and where the result
goes (sinks). flow.py turns these facts into the block pins and wires of the source guide.

Each .cpp is parsed once with the flags CMake used (build/<pkg>/CMakeFiles/<exe>.dir/flags.make),
in parallel, and cached in flow_cache/ keyed by the content of every project file it includes,
so a rebuild re-parses only the translation units a change touched.

Needs the clang Python bindings (pip3 install --user clang==20.1.5) and libclang-20.
"""
import glob
import hashlib
import json
import os
import re
import shlex
import sys
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
CACHE = os.path.join(HERE, 'flow_cache')
LIBCLANG = ['/usr/lib/llvm-20/lib/libclang.so', '/usr/lib/x86_64-linux-gnu/libclang-20.so.1']
RESOURCE_DIR = '/usr/lib/llvm-20/lib/clang/20'
VERSION = 4  # bump when the fact format changes, so stale cache entries are re-parsed

# container and Eigen methods that change their object (a non-const call is not enough:
# a range-for over a member in a non-const method calls the non-const begin())
MUTATORS = {'push_back', 'emplace_back', 'emplace', 'insert', 'erase', 'clear', 'resize', 'reserve', 'assign',
            'swap', 'reset', 'pop_back', 'pop_front', 'push_front', 'push', 'pop', 'setZero', 'setOnes',
            'setIdentity', 'fill', 'update', 'set', 'add', 'merge', 'shrink_to_fit', 'conservativeResize'}
ASSIGN_OPS = {'operator=', 'operator+=', 'operator-=', 'operator*=', 'operator/=', 'operator|=', 'operator&=',
              'operator<<='}
ACCESS_OPS = {'operator[]', 'operator->', 'operator*', 'at', 'front', 'back', 'data', 'get', 'value', 'operator()'}
TIMER_FNS = {'create_wall_timer', 'create_timer'}


def _ci():
    import clang.cindex as ci
    if not ci.Config.loaded:
        for lib in LIBCLANG:
            if os.path.exists(lib):
                ci.Config.set_library_file(lib)
                break
    return ci


def available():
    try:
        _ci().Index.create()
        return True
    except Exception as e:  # noqa: BLE001
        return f'{type(e).__name__}: {e}'


# ---------------------------------------------------------------- which TUs, with which flags

def cmake_executables(pkg):
    path = os.path.join(WS, 'src', pkg, 'CMakeLists.txt')
    if not os.path.exists(path):
        return {}
    txt = open(path).read()
    out = {}
    for m in re.finditer(r'add_executable\(\s*(\w+)(.*?)\)', txt, re.S):
        out[m.group(1)] = [f'src/{pkg}/' + s for s in m.group(2).split() if s.endswith('.cpp')]
    return out


def flags_for(pkg, exe):
    fm = os.path.join(WS, 'build', pkg, 'CMakeFiles', f'{exe}.dir', 'flags.make')
    if not os.path.exists(fm):
        return None
    txt = open(fm).read()
    args = []
    for k in ('CXX_DEFINES', 'CXX_INCLUDES', 'CXX_FLAGS'):
        m = re.search(k + r' = (.*)', txt)
        if m:
            args += shlex.split(m.group(1))
    return [a for a in args if not a.startswith(('-O', '-W'))] + ['-resource-dir', RESOURCE_DIR]


def translation_units(nodes):
    """nodes: extracted.json 'nodes'. Returns [(cpp, args)] once per .cpp, and problems."""
    tus, problems, seen = [], [], set()
    for node, r in nodes.items():
        pkg = r['package']
        exes = cmake_executables(pkg)
        for f in r['files']:
            if not f.endswith('.cpp') or f in seen:
                continue
            seen.add(f)
            exe = next((e for e, srcs in exes.items() if f in srcs and (e == node or node in e)), None) \
                or next((e for e, srcs in exes.items() if f in srcs), None)
            stem = os.path.splitext(os.path.basename(f))[0]
            # a foreach() over node names hides the executable from the regex: try the node and file names
            args = next((a for a in (flags_for(pkg, e) for e in (exe, node, stem) if e) if a), None)
            if args is None:
                problems.append(f'no CMake flags for {f} (build {pkg} with colcon first)')
                continue
            tus.append((f, args))
    return tus, problems


# ---------------------------------------------------------------- AST analysis of one TU

def _rel(path):
    p = os.path.realpath(path)
    return os.path.relpath(p, WS) if p.startswith(WS + os.sep) else None


def _in_project(cur):
    f = cur.location.file if cur is not None else None
    if f is None:
        return False
    r = _rel(f.name)
    return r is not None and r.startswith('src' + os.sep)


def _type_info(ci, t):
    """(spelling, written) where written = a non-const lvalue reference (the callee may write it)."""
    k = t.kind
    if k == ci.TypeKind.LVALUEREFERENCE:
        return t.spelling, not t.get_pointee().is_const_qualified()
    return t.spelling, False


def analyze_tu(job):
    cpp, args = job
    ci = _ci()
    K = ci.CursorKind
    idx = ci.Index.create()
    tu = idx.parse(os.path.join(WS, cpp), args=args)
    errors = [f'{d.location.file}:{d.location.line}: {d.spelling}' for d in tu.diagnostics if d.severity >= 3]
    includes = sorted({r for inc in tu.get_includes() for r in [_rel(inc.include.name)] if r and r.startswith('src')})
    fns = []

    parent = {}

    def index_parents(c):
        stack = [c]
        while stack:
            p = stack.pop()
            for ch in p.get_children():
                parent[ch.hash] = p
                stack.append(ch)

    def par(c):
        return parent.get(c.hash)

    def children(c):
        return list(c.get_children())

    def is_callee_ref(op_call, ch):
        r = ch.referenced
        return r is not None and op_call.referenced is not None and r == op_call.referenced and ch.kind in (K.UNEXPOSED_EXPR, K.DECL_REF_EXPR)

    def op_operands(call):
        """operands of an overloaded-operator call, without the callee reference"""
        return [ch for ch in children(call) if not is_callee_ref(call, ch)]

    def tokens(c):
        try:
            return [t.spelling for t in c.get_tokens()]
        except Exception:  # noqa: BLE001
            return []

    def project_fn(ref):
        return ref is not None and ref.kind in (K.CXX_METHOD, K.FUNCTION_DECL, K.FUNCTION_TEMPLATE) and _in_project(ref)

    # -------------------------------------------------- one function (or callback lambda) body
    def analyze_fn(F, body, params, cls_usrs, name, kind_extra):
        refs = {}          # decl hash -> [DeclRef nodes]
        decls = {}         # decl hash -> decl cursor (locals and params)
        assigns = []       # (lhs node, rhs node, compound)
        calls = []         # project CALL_EXPR nodes in source order
        callbacks = []     # (lambda or method ref, kind, topic expr node, type text)
        skip = set()
        field_access = []  # (field name, node)
        param_hashes = {p.hash: p for p in params}

        # callback lambdas become their own blocks: find them first and skip their bodies here
        for n in body.walk_preorder():
            if n.kind == K.CALL_EXPR and n.spelling in ({'create_subscription'} | TIMER_FNS):
                ch = children(n)
                cb = None
                for a in n.get_arguments():
                    for x in a.walk_preorder():
                        if x.kind == K.LAMBDA_EXPR:
                            cb = ('lambda', x)
                            break
                        if x.kind in (K.DECL_REF_EXPR, K.MEMBER_REF_EXPR) and project_fn(x.referenced) and x.referenced.kind == K.CXX_METHOD:
                            cb = ('method', x.referenced)
                            break
                    if cb:
                        break
                targs = list(n.get_arguments())
                topic = targs[0] if n.spelling == 'create_subscription' and targs else None
                mtype = ''
                m = re.search(r'create_subscription\s*<\s*([^>]+?)\s*>', ' '.join(tokens(n))[:400])
                if m:
                    mtype = m.group(1).replace(' ', '')
                if cb:
                    callbacks.append((cb, 'topic' if n.spelling == 'create_subscription' else 'timer', topic, mtype, n.location.line))
                    if cb[0] == 'lambda':
                        skip.add(cb[1].hash)
                del ch

        nodes = []
        stack = [body]
        while stack:
            n = stack.pop()
            nodes.append(n)
            for ch in reversed(children(n)):
                if ch.hash in skip:
                    continue
                stack.append(ch)
        for n in nodes:
            if n.kind == K.DECL_REF_EXPR and n.referenced is not None:
                r = n.referenced
                if r.kind in (K.PARM_DECL, K.VAR_DECL):
                    refs.setdefault(r.hash, []).append(n)
                    decls[r.hash] = r
            elif n.kind == K.VAR_DECL:
                decls[n.hash] = n
            elif n.kind == K.CALL_EXPR and project_fn(n.referenced) and not n.spelling.startswith('operator'):
                calls.append(n)
        call_ix = {c.hash: i for i, c in enumerate(calls)}

        def this_field(n):
            """n is a MEMBER_REF_EXPR on this -> field name"""
            if n.kind != K.MEMBER_REF_EXPR or n.referenced is None or n.referenced.kind != K.FIELD_DECL:
                return None
            sp = n.referenced.semantic_parent
            if sp is None or sp.get_usr() not in cls_usrs:
                return None
            ch = children(n)
            if not ch or (len(ch) == 1 and ch[0].kind == K.CXX_THIS_EXPR):
                return n.referenced.spelling
            return None

        aliases = {}  # local reference var hash -> root tuple

        def root(n):
            """the variable an lvalue expression is rooted in: ('field'|'param'|'local', name, decl)"""
            seen = 0
            while n is not None and seen < 40:
                seen += 1
                f = this_field(n)
                if f:
                    return ('field', f, None)
                if n.kind == K.DECL_REF_EXPR:
                    r = n.referenced
                    if r is None:
                        return None
                    if r.hash in aliases:
                        return aliases[r.hash]
                    if r.hash in param_hashes:
                        return ('param', r.spelling, r)
                    if r.kind == K.VAR_DECL and r.hash in decls:
                        return ('local', r.spelling, r)
                    return None
                ch = children(n)
                if n.kind in (K.UNEXPOSED_EXPR, K.PAREN_EXPR, K.MEMBER_REF_EXPR, K.ARRAY_SUBSCRIPT_EXPR, K.UNARY_OPERATOR,
                              K.CSTYLE_CAST_EXPR, K.CXX_STATIC_CAST_EXPR, K.CXX_FUNCTIONAL_CAST_EXPR):
                    n = ch[-1] if n.kind in (K.CSTYLE_CAST_EXPR, K.CXX_STATIC_CAST_EXPR, K.CXX_FUNCTIONAL_CAST_EXPR) and ch else (ch[0] if ch else None)
                    continue
                if n.kind == K.CALL_EXPR and n.spelling in ACCESS_OPS:
                    ops = op_operands(n)
                    n = ops[0] if ops else None
                    if n is not None and n.kind == K.MEMBER_REF_EXPR and not this_field(n):
                        c2 = children(n)
                        n = c2[0] if c2 else None
                    continue
                return None
            return None

        # ---- accesses: read / write per variable occurrence
        def climb_access(n):
            """climb through member access, subscripts and dereference; returns the outermost access node"""
            top = n
            while True:
                p = par(top)
                if p is None:
                    return top
                pc = children(p)
                if p.kind in (K.UNEXPOSED_EXPR, K.PAREN_EXPR):
                    top = p
                elif p.kind == K.MEMBER_REF_EXPR and p.referenced is not None and p.referenced.kind == K.FIELD_DECL:
                    top = p
                elif p.kind == K.ARRAY_SUBSCRIPT_EXPR and pc and pc[0] == top:
                    top = p
                elif p.kind == K.CALL_EXPR and p.spelling in ('operator[]', 'operator*', 'operator->') and op_operands(p)[:1] == [top]:
                    top = p
                elif p.kind == K.UNARY_OPERATOR and tokens(p)[:1] == ['*']:
                    top = p
                else:
                    return top

        def access_kind(n):
            """'r', 'w' or 'rw' for an occurrence n; also returns (call, argindex) for an out-argument"""
            top = climb_access(n)
            p = par(top)
            if p is None:
                return 'r', None
            pc = children(p)
            if p.kind == K.BINARY_OPERATOR and pc and pc[0] == top and str(p.binary_operator).endswith('.Assign'):
                return 'w', None
            if p.kind == K.COMPOUND_ASSIGNMENT_OPERATOR and pc and pc[0] == top:
                return 'rw', None
            if p.kind == K.UNARY_OPERATOR and ({'++', '--'} & set(tokens(p)[:1] + tokens(p)[-1:])):
                return 'rw', None
            if p.kind == K.CALL_EXPR and p.spelling in ASSIGN_OPS and op_operands(p)[:1] == [top]:
                return ('w' if p.spelling == 'operator=' else 'rw'), None
            if p.kind == K.MEMBER_REF_EXPR and p.referenced is not None and p.referenced.kind in (K.CXX_METHOD, K.FUNCTION_TEMPLATE):
                # method call on the variable: var.method(...)
                m = p.referenced
                if m.kind == K.CXX_METHOD and m.is_const_method():
                    return 'r', None
                if m.spelling in MUTATORS or project_fn(m):
                    return 'rw', None
                return 'r', None
            if p.kind == K.CALL_EXPR and p.referenced is not None and p.spelling not in ASSIGN_OPS:
                args = list(p.get_arguments())
                for i, a in enumerate(args):
                    if a == top or (a.kind == K.UNEXPOSED_EXPR and children(a)[:1] == [top]):
                        ref = p.referenced
                        try:
                            pargs = list(ref.get_arguments())
                        except Exception:  # noqa: BLE001
                            pargs = []
                        if i < len(pargs) and _type_info(ci, pargs[i].type)[1]:
                            return 'rw', (p, i)
                        return 'r', None
            if p.kind == K.VAR_DECL and p.type.kind == ci.TypeKind.LVALUEREFERENCE and not p.type.get_pointee().is_const_qualified():
                return 'alias', p
            return 'r', None

        reads, writes, param_written = {}, {}, set()
        pubs = []
        occ = []
        at = {}  # pin id (or pub:<field>) -> every line of this body where the pin acts

        def mark(key, line):
            if line not in at.setdefault(key, []):
                at[key].append(line)
        for n in nodes:
            f = this_field(n)
            if f:
                occ.append((n, ('field', f, None)))
            elif n.kind == K.DECL_REF_EXPR and n.referenced is not None and n.referenced.hash in param_hashes:
                occ.append((n, ('param', n.referenced.spelling, n.referenced)))
            elif n.kind == K.DECL_REF_EXPR and n.referenced is not None and n.referenced.hash in aliases:
                occ.append((n, aliases[n.referenced.hash]))
        # aliases first (a non-const reference local bound to a field or parameter)
        for n, rt in list(occ):
            k, extra = access_kind(n)
            if k == 'alias':
                aliases[extra.hash] = rt
        for n in nodes:
            if n.kind == K.DECL_REF_EXPR and n.referenced is not None and n.referenced.hash in aliases:
                if not any(o is n for o, _ in occ):
                    occ.append((n, aliases[n.referenced.hash]))
        for n, rt in occ:
            k, _ = access_kind(n)
            if k == 'alias':
                k = 'r'
            kind, nm, _d = rt
            line = n.location.line
            if kind == 'field':
                if 'r' in k:
                    reads.setdefault(nm, line)
                    mark(f'i:s:{nm}', line)
                if 'w' in k:
                    writes.setdefault(nm, line)
                    mark(f'o:s:{nm}', line)
            elif kind == 'param':
                mark(f'i:p:{nm}', line)
                if 'w' in k:
                    param_written.add(nm)
                    mark(f'o:p:{nm}', line)
        for n in nodes:
            if n.kind == K.RETURN_STMT and children(n):
                mark('o:r', n.location.line)

        # publish calls: <field>->publish(x) or <field>.publish(x)
        pub_calls = {}
        for n in nodes:
            if n.kind == K.CALL_EXPR and n.spelling == 'publish':
                ch = children(n)
                obj = ch[0] if ch else None
                rt = None
                if obj is not None and obj.kind == K.MEMBER_REF_EXPR:
                    c2 = children(obj)
                    rt = root(c2[0]) if c2 else None
                if rt and rt[0] == 'field':
                    pubs.append((rt[1], n.location.line))
                    pub_calls[n.hash] = rt[1]
                    mark(f'pub:{rt[1]}', n.location.line)
        pub_fields = {f for f, _ in pubs}

        # ---- data flow: origins of a value, sinks of a value
        def var_inits(v):
            """value expressions flowing into local v"""
            out = []
            vd = decls.get(v.hash, v)
            p = par(vd)
            if p is not None and p.kind == K.CXX_FOR_RANGE_STMT:
                ch = children(p)
                if len(ch) >= 2:
                    out.append(('expr', ch[1]))
            else:
                ch = [c for c in children(vd) if c.kind not in (K.TYPE_REF, K.NAMESPACE_REF, K.TEMPLATE_REF, K.PARM_DECL)]
                if ch:
                    out.append(('expr', ch[-1]))
            for r in refs.get(v.hash, []):
                top = climb_access(r)
                p = par(top)
                if p is None:
                    continue
                pc = children(p)
                if p.kind in (K.BINARY_OPERATOR, K.COMPOUND_ASSIGNMENT_OPERATOR) and len(pc) == 2 and pc[0] == top and \
                        (p.kind == K.COMPOUND_ASSIGNMENT_OPERATOR or str(p.binary_operator).endswith('.Assign')):
                    out.append(('expr', pc[1]))
                elif p.kind == K.CALL_EXPR and p.spelling in ASSIGN_OPS:
                    ops = op_operands(p)
                    if ops[:1] == [top] and len(ops) > 1:
                        out.append(('expr', ops[1]))
                elif p.kind == K.MEMBER_REF_EXPR and p.referenced is not None and p.referenced.spelling in MUTATORS:
                    call = par(p)
                    if call is not None and call.kind == K.CALL_EXPR:
                        for a in call.get_arguments():
                            out.append(('expr', a))
                else:
                    k, oa = access_kind(r)
                    if oa and oa[0].hash in call_ix:
                        out.append(('out', call_ix[oa[0].hash], oa[1]))
            return out

        def origins(e, seen):
            res = []
            stack = [e]
            while stack:
                n = stack.pop()
                if n.hash in skip or n.kind == K.LAMBDA_EXPR:
                    continue
                if n.kind == K.CALL_EXPR and n.hash in call_ix:
                    res.append({'k': 'ret', 'c': call_ix[n.hash]})
                    continue
                f = this_field(n)
                if f:
                    res.append({'k': 'state', 'n': f})
                    continue
                if n.kind == K.DECL_REF_EXPR and n.referenced is not None:
                    r = n.referenced
                    if r.hash in param_hashes:
                        res.append({'k': 'param', 'n': r.spelling})
                    elif r.hash in aliases:
                        a = aliases[r.hash]
                        res.append({'k': 'state' if a[0] == 'field' else 'param', 'n': a[1]})
                    elif r.kind == K.VAR_DECL and r.hash in decls and r.hash not in seen:
                        seen.add(r.hash)
                        for item in var_inits(r):
                            if item[0] == 'expr':
                                res += origins(item[1], seen)
                            else:
                                res.append({'k': 'out', 'c': item[1], 'p': item[2]})
                    continue
                stack.extend(children(n))
            return res

        def sinks_of_var(v, seen, exclude=None):
            res = []
            if v.hash in seen:
                return res
            seen.add(v.hash)
            for r in refs.get(v.hash, []):
                k, oa = access_kind(r)
                if k == 'w':
                    continue
                if oa is not None and exclude is not None and oa[0].hash == exclude[0] and oa[1] == exclude[1]:
                    continue
                res += sinks(r, seen)
            return res

        def sinks(n, seen):
            """where the value of expression n goes"""
            cur = n
            for _ in range(60):
                p = par(cur)
                if p is None or p.hash in skip:
                    return [{'k': 'use', 'l': n.location.line}]
                pc = children(p)
                if p.kind == K.VAR_DECL:
                    return sinks_of_var(p, seen)
                if p.kind == K.RETURN_STMT:
                    return [{'k': 'ret'}]
                if p.kind in (K.BINARY_OPERATOR, K.COMPOUND_ASSIGNMENT_OPERATOR) and len(pc) == 2 and \
                        (p.kind == K.COMPOUND_ASSIGNMENT_OPERATOR or str(p.binary_operator).endswith('.Assign')):
                    if pc[1] == cur:
                        return target_sinks(pc[0], seen)
                    return [{'k': 'use', 'l': p.location.line}]
                if p.kind == K.CALL_EXPR and p.spelling in ASSIGN_OPS:
                    ops = op_operands(p)
                    if len(ops) > 1 and ops[1] == cur:
                        return target_sinks(ops[0], seen)
                    return [{'k': 'use', 'l': p.location.line}]
                if p.kind == K.CALL_EXPR and p.hash in pub_calls:
                    return [{'k': 'pub', 'f': pub_calls[p.hash]}]
                if p.kind == K.CALL_EXPR and p.hash in call_ix:
                    args = list(p.get_arguments())
                    for i, a in enumerate(args):
                        if a == cur:
                            return [{'k': 'arg', 'c': call_ix[p.hash], 'p': i}]
                    return [{'k': 'use', 'l': p.location.line}]  # object of a project method
                if p.kind == K.MEMBER_REF_EXPR and p.referenced is not None and p.referenced.spelling in MUTATORS:
                    pass
                if p.kind == K.CALL_EXPR:
                    # a value handed to a container mutator flows into that container
                    callee = pc[0] if pc else None
                    if callee is not None and callee.kind == K.MEMBER_REF_EXPR and callee.referenced is not None \
                            and callee.referenced.spelling in MUTATORS and cur != callee:
                        c2 = children(callee)
                        if c2:
                            return target_sinks(c2[0], seen)
                if p.kind in (K.IF_STMT, K.WHILE_STMT, K.FOR_STMT, K.SWITCH_STMT, K.DO_STMT, K.COMPOUND_STMT, K.CXX_FOR_RANGE_STMT):
                    if p.kind == K.CXX_FOR_RANGE_STMT and len(pc) >= 2 and pc[1] == cur:
                        return sinks_of_var(pc[0], seen)
                    return [{'k': 'use', 'l': cur.location.line}]
                cur = p
            return [{'k': 'use', 'l': n.location.line}]

        def target_sinks(lhs, seen):
            rt = root(lhs)
            if rt is None:
                return [{'k': 'use', 'l': lhs.location.line}]
            if rt[0] == 'field':
                return [{'k': 'state', 'n': rt[1]}]
            if rt[0] == 'param':
                return [{'k': 'out', 'n': rt[1]}]
            return sinks_of_var(rt[2], seen)

        def dedupe(xs):
            out, keys = [], set()
            for x in xs:
                key = json.dumps(x, sort_keys=True)
                if key not in keys:
                    keys.add(key)
                    out.append(x)
            return out

        call_facts = []
        for c in calls:
            ref = c.referenced
            d = ref.get_definition() or ref
            try:
                pargs = list(ref.get_arguments())
            except Exception:  # noqa: BLE001
                pargs = []
            args = []
            for i, a in enumerate(c.get_arguments()):
                args.append({'p': i, 'o': dedupe(origins(a, set()))})
            outs = []
            for i, a in enumerate(c.get_arguments()):
                if i < len(pargs) and _type_info(ci, pargs[i].type)[1]:
                    rt = root(a)
                    if rt is None:
                        continue
                    if rt[0] == 'field':
                        s = [{'k': 'state', 'n': rt[1]}]
                    elif rt[0] == 'param':
                        s = [{'k': 'out', 'n': rt[1]}]
                    else:
                        s = sinks_of_var(rt[2], set(), exclude=(c.hash, i))
                    outs.append({'p': i, 's': dedupe(s)})
            void = ref.result_type.kind == ci.TypeKind.VOID or ref.kind == K.CONSTRUCTOR
            call_facts.append({'usr': d.get_usr(), 'name': ref.spelling, 'l': c.location.line, 'args': args,
                               's': [] if void else dedupe(sinks(c, set())), 'outs': outs})

        cb_facts = []
        for cb, kind, topic, mtype, line in callbacks:
            tex = topic_text(topic) if topic is not None else None
            if cb[0] == 'method':
                cb_facts.append({'kind': kind, 'topic': tex, 'type': mtype, 'l': line, 'method': cb[1].get_usr()})
            else:
                lam = cb[1]
                lparams = [ch for ch in children(lam) if ch.kind == K.PARM_DECL]
                lbody = next((ch for ch in children(lam) if ch.kind == K.COMPOUND_STMT), None)
                sub = analyze_fn(lam, lbody, lparams, cls_usrs, None, None) if lbody is not None else None
                if sub is not None:
                    sub.update({'lambda': True, 'line': lam.location.line, 'end': lam.extent.end.line,
                                'params': [{'n': p.spelling, 't': _type_info(ci, p.type)[0], 'w': _type_info(ci, p.type)[1]} for p in lparams],
                                'ret': None})
                cb_facts.append({'kind': kind, 'topic': tex, 'type': mtype, 'l': line, 'lambda': sub})

        # publisher and subscription handles are wiring, not data state
        handle = lambda f: f in pub_fields or re.search(r'(^|_)(pub|sub|timer)s?(_|$)', f) is not None  # noqa: E731
        pub_fields_created = {}
        for lhs, rhs in iter_assigns(nodes):
            rt = root(lhs)
            if rt and rt[0] == 'field':
                for x in rhs.walk_preorder():
                    if x.kind == K.CALL_EXPR and x.spelling == 'create_publisher':
                        a = list(x.get_arguments())
                        m = re.search(r'create_publisher\s*<\s*([^>]+?)\s*>', ' '.join(tokens(x))[:400])
                        pub_fields_created[rt[1]] = {'topic': topic_text(a[0]) if a else None,
                                                     'type': m.group(1).replace(' ', '') if m else ''}
                        break
        return {'reads': {k: v for k, v in reads.items() if not handle(k)},
                'writes': {k: v for k, v in writes.items() if not handle(k)},
                'param_written': sorted(param_written), 'pubs': pubs, 'calls': call_facts, 'callbacks': cb_facts,
                'publishers': pub_fields_created, 'at': {k: sorted(v) for k, v in at.items()}}

    def iter_assigns(nodes):
        for n in nodes:
            ch = children(n)
            if n.kind == K.BINARY_OPERATOR and len(ch) == 2 and str(n.binary_operator).endswith('.Assign'):
                yield ch[0], ch[1]
            elif n.kind == K.CALL_EXPR and n.spelling == 'operator=':
                ops = op_operands(n)
                if len(ops) == 2:
                    yield ops[0], ops[1]

    def topic_text(e):
        """a topic argument: the literal, or '<expr>' (flow.py resolves parameters)"""
        for x in e.walk_preorder():
            if x.kind == K.STRING_LITERAL:
                t = x.spelling
                return t[1:-1] if t.startswith('"') else t
        toks = tokens(e)
        return '<' + ''.join(toks)[:60] + '>'

    # -------------------------------------------------- every function defined in a project file
    FN_KINDS = (K.CXX_METHOD, K.FUNCTION_DECL, K.CONSTRUCTOR, K.DESTRUCTOR, K.FUNCTION_TEMPLATE)

    def class_usrs(F):
        sp = F.semantic_parent
        out = set()
        if sp is not None and sp.kind in (K.CLASS_DECL, K.STRUCT_DECL, K.CLASS_TEMPLATE):
            out.add(sp.get_usr())
            for ch in sp.get_children():
                if ch.kind == K.CXX_BASE_SPECIFIER and ch.referenced is not None and _in_project(ch.referenced):
                    out.add(ch.referenced.get_usr())
        return out

    def visit(c):
        for ch in c.get_children():
            if not _in_project(ch):
                continue
            if ch.kind in FN_KINDS and ch.is_definition():
                body = next((x for x in ch.get_children() if x.kind in (K.COMPOUND_STMT, K.CXX_TRY_STMT)), None)  # try: a function-try-block
                if body is None:
                    continue
                index_parents(ch)
                params = [x for x in ch.get_children() if x.kind == K.PARM_DECL]
                cls = class_usrs(ch)
                sp = ch.semantic_parent
                qual = (sp.spelling + '::' if sp is not None and sp.kind in (K.CLASS_DECL, K.STRUCT_DECL, K.CLASS_TEMPLATE) else '') + ch.spelling
                facts = analyze_fn(ch, body, params, cls, qual, None)
                ret = None
                if ch.kind not in (K.CONSTRUCTOR, K.DESTRUCTOR) and ch.result_type.kind != ci.TypeKind.VOID:
                    ret = ch.result_type.spelling
                facts.update({'usr': ch.get_usr(), 'file': _rel(ch.location.file.name), 'line': ch.location.line,
                              'start': ch.extent.start.line, 'end': ch.extent.end.line, 'name': qual,
                              'cls': sorted(cls)[0] if cls else None, 'cls_name': sp.spelling if cls else None,
                              'ctor': ch.kind == K.CONSTRUCTOR,
                              'params': [{'n': p.spelling, 't': _type_info(ci, p.type)[0], 'w': _type_info(ci, p.type)[1]} for p in params],
                              'ret': ret})
                fns.append(facts)
            elif ch.kind in (K.NAMESPACE, K.CLASS_DECL, K.STRUCT_DECL, K.CLASS_TEMPLATE, K.UNEXPOSED_DECL, K.LINKAGE_SPEC):
                visit(ch)

    visit(tu.cursor)
    return {'cpp': cpp, 'includes': includes, 'errors': errors[:10], 'fns': fns}


# ---------------------------------------------------------------- cache + driver

def _key(cpp, args, includes):
    h = hashlib.sha1(f'v{VERSION}\n{cpp}\n{" ".join(args)}'.encode())
    h.update(open(os.path.join(HERE, 'flow_cpp.py'), 'rb').read())
    for f in [cpp] + includes:
        p = os.path.join(WS, f)
        h.update(f.encode() + (open(p, 'rb').read() if os.path.exists(p) else b'missing'))
    return h.hexdigest()


def _cache_path(cpp):
    return os.path.join(CACHE, cpp.replace('/', '__') + '.json')


def collect(nodes, log=print):
    """facts for every C++ function of the given nodes, re-parsing only changed TUs"""
    tus, problems = translation_units(nodes)
    os.makedirs(CACHE, exist_ok=True)
    results, todo = {}, []
    for cpp, args in tus:
        cp = _cache_path(cpp)
        if os.path.exists(cp):
            try:
                c = json.load(open(cp))
                if c.get('key') == _key(cpp, args, c['data']['includes']):
                    results[cpp] = c['data']
                    continue
            except Exception:  # noqa: BLE001
                pass
        todo.append((cpp, args))
    if todo:
        ok = available()
        if ok is not True:
            problems.append(f'clang Python bindings unavailable ({ok}); {len(todo)} translation unit(s) use a stale or no cache '
                            '(pip3 install --user clang==20.1.5)')
            for cpp, args in todo:
                cp = _cache_path(cpp)
                if os.path.exists(cp):
                    results[cpp] = json.load(open(cp))['data']
        else:
            log(f'flow: parsing {len(todo)} translation unit(s) with libclang ...')
            with Pool(min(len(todo), os.cpu_count() or 4)) as pool:
                for (cpp, args), data in zip(todo, pool.map(analyze_tu, todo)):
                    results[cpp] = data
                    json.dump({'key': _key(cpp, args, data['includes']), 'data': data}, open(_cache_path(cpp), 'w'))
    for cpp in [c for c in glob.glob(os.path.join(CACHE, '*.json'))]:
        if os.path.basename(cpp)[:-5].replace('__', '/') not in {t for t, _ in tus}:
            os.remove(cpp)
    for cpp, data in results.items():
        for e in data['errors']:
            problems.append(f'clang error in {cpp}: {e}')
    fns, seen = [], set()
    for cpp in sorted(results):
        for f in results[cpp]['fns']:
            key = (f['usr'], f['file'], f['line'])  # main() has one USR in every TU
            if key in seen:
                continue
            seen.add(key)
            fns.append(f)
    return fns, problems


if __name__ == '__main__':
    ex = json.load(open(os.path.join(HERE, 'extracted.json')))
    fns, probs = collect(ex['nodes'])
    print(len(fns), 'functions;', probs or 'no problems')
    if len(sys.argv) > 1:
        for f in fns:
            if sys.argv[1] in f['name']:
                print(json.dumps(f, indent=1)[:6000])
