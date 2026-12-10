"""flow.py - turn the data-flow facts (flow_cpp.py, flow_py.py) into one block per function:
input pins on the left (parameters, member state it reads, the topic or timer that triggers it),
output pins on the right (return value, written out-parameters, member state it writes, topics
it publishes), and for every pin the functions at the other end of its wires.

An input pin lists where its value comes from (upstream), an output pin where it goes
(downstream). Endpoints are [function id, pin id or '', line, note]; a function id is
'<file>:<first line>' as in the guide's function list, or '<file>:<line>:cb' for a callback
lambda (a block of its own, not a row in the list).
"""
import os
import re
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(WS, 'local', 'kb', 'architecture'))
import flow_cpp  # noqa: E402
import flow_py  # noqa: E402
import layout as Lo  # noqa: E402  (launch remaps and config-driven topics, shared with the architecture page)


# topic expressions that only exist at run time (built from a parameter string): shown as an
# unresolved pin with this note instead of reported as a gap
RUNTIME_TOPICS = {
    ('src/robot_bringup/src/odom_compare.cpp', 'r.in_topic'): 'from the relays parameter ("<in>:<out>:<frame>" per entry)',
    ('src/robot_bringup/src/odom_compare.cpp', 'r.out_topic'): 'from the relays parameter ("<in>:<out>:<frame>" per entry)',
}


def _norm(t):
    return t if t.startswith(('/', '<')) else '/' + t


def build(src, files, log=print):
    """src: extracted.json; files: build.py's per-file item table. Returns (blocks, problems)."""
    problems = []
    cpp_nodes = {n: r for n, r in src['nodes'].items() if any(f.endswith('.cpp') for f in r['files'])}
    facts, p1 = flow_cpp.collect(cpp_nodes, log=log)
    problems += p1
    py_files = sorted({f for r in src['nodes'].values() for f in r['files'] if f.endswith('.py')})
    facts += flow_py.scan_files(py_files, WS)

    # ---------------------------------------------------------------- ids
    def item_for(f, line):
        best = None
        for it in files.get(f, {}).get('items', []):
            if it['k'] == 'fn' and it['l'] <= line <= it['e'] and (best is None or it['l'] > best['l']):
                best = it
        return best

    blocks, by_usr, fact_of = {}, {}, {}
    for F in facts:
        if F['file'] not in files:
            continue
        it = item_for(F['file'], F['line'])
        fid = f"{F['file']}:{it['l']}" if it else f"{F['file']}:{F['start']}"
        if fid in blocks:  # two clang definitions inside one listed item (e.g. a local struct method)
            continue
        blocks[fid] = {'n': F['name'], 'f': F['file'], 'l': it['l'] if it else F['start'], 'e': F['end'],
                       'x': 0 if it else 1, 'nodes': files[F['file']]['users'], 'cls': F['cls'], 'ctor': bool(F['ctor'])}
        by_usr[F['usr']] = fid
        fact_of[fid] = F
        # callback lambdas: their own blocks
        for cb in F['callbacks']:
            lam = cb.get('lambda')
            if not lam:
                continue
            lid = f"{F['file']}:{lam['line']}:cb"
            what = cb['topic'] if cb['kind'] == 'topic' else 'timer'
            lam.update({'usr': lid, 'file': F['file'], 'name': f"{F['cls_name'] or F['name']}::({what} callback)", 'cls': F['cls'],
                        'cls_name': F['cls_name'], 'ctor': False, 'start': lam['line'], 'callbacks': [], 'publishers': {}})
            blocks[lid] = {'n': lam['name'], 'f': F['file'], 'l': lam['line'], 'e': lam['end'], 'x': 1,
                           'owner': fid, 'nodes': files[F['file']]['users'], 'cls': F['cls'], 'ctor': False}
            by_usr[lid] = lid
            fact_of[lid] = lam

    # ---------------------------------------------------------------- topics
    def resolve_topic(fid, t):
        """'<expr>' -> [topics] via a config placeholder or the literal the expression is assigned"""
        if t is None:
            return []
        if not t.startswith('<'):
            return [_norm(t)]
        expr = t[1:-1]
        for node in blocks[fid]['nodes']:
            ph = Lo.PLACEHOLDERS.get((node, expr))
            if ph:
                cfg = yaml.safe_load(open(os.path.join(WS, ph['config'])))
                params = cfg['/**']['ros__parameters'] if '/**' in cfg else next(iter(cfg.values()))['ros__parameters']
                return [_norm(x) for x in params[ph['key']]]
        if (blocks[fid]['f'], expr) in RUNTIME_TOPICS:
            return []
        tail = re.split(r'\.|->', expr)[-1].replace('()', '')
        text = open(os.path.join(WS, blocks[fid]['f'])).read()
        m = re.search(r'\b' + re.escape(tail) + r'\s*=\s*[^\n]*?["\'](/[^"\']+)["\']', text)
        if m:
            return [m.group(1)]
        problems.append(f'flow: cannot resolve topic {t} in {blocks[fid]["f"]}')
        return []

    def effective(fid, topic):
        """topic name per setup after the launch remaps: {name: setups or None (all)}"""
        out = {topic: None}
        for node in blocks[fid]['nodes']:
            for n, a, b, st in Lo.REMAPS:
                if n == node and _norm(a) == topic:
                    out[_norm(b)] = list(st)
        return out

    class_pubs = {}  # cls -> field -> {topic, type}
    for fid, F in fact_of.items():
        for fld, v in F.get('publishers', {}).items():
            class_pubs.setdefault(F['cls'], {})[fld] = v

    pins = {fid: {} for fid in blocks}

    def pin(fid, pid, side, kind, label, typ='', **kw):
        p = pins[fid].get(pid)
        if p is None:
            p = pins[fid][pid] = {'id': pid, 'side': side, 'k': kind, 'n': label, 't': typ, 'ends': [], **kw}
        return p

    # trigger / subscription pins first, so a callback's message parameter carries its topic
    sub_of, pub_of = {}, {}  # topic -> [(fid, pin, setups)]
    for fid, F in list(fact_of.items()):
        for cb in F.get('callbacks', []):
            target = by_usr.get(cb['method']) if cb.get('method') else (f"{F['file']}:{cb['lambda']['line']}:cb" if cb.get('lambda') else None)
            if target is None or target not in fact_of:
                continue
            T = fact_of[target]
            if cb['kind'] == 'timer':
                pin(target, 'i:trig', 'in', 'trig', 'timer', note=f"timer created in {F['name']} (L{cb['l']})")
                continue
            for topic in resolve_topic(fid, cb['topic']):
                if T['params']:
                    pid = f"i:p:{T['params'][0]['n']}"
                    p = pin(target, pid, 'in', 'topic', T['params'][0]['n'], cb['type'] or T['params'][0]['t'])
                else:
                    pid = 'i:trig'
                    p = pin(target, pid, 'in', 'topic', topic, cb['type'])
                p.setdefault('topics', [])
                if topic not in p['topics']:
                    p['topics'].append(topic)
                for name, st in effective(target, topic).items():
                    sub_of.setdefault(name, []).append((target, pid, st))
    for fid, F in fact_of.items():
        for p in F['params']:
            pin(fid, f"i:p:{p['n']}", 'in', 'param', p['n'], p['t'])
        for fld in sorted(F['reads'], key=lambda k: F['reads'][k]):
            pin(fid, f'i:s:{fld}', 'in', 'state', fld)
        if F.get('ret'):
            pin(fid, 'o:r', 'out', 'ret', 'return', F['ret'])
        for p in F['params']:
            if p['n'] in F['param_written'] and p['w']:
                pin(fid, f"o:p:{p['n']}", 'out', 'param', p['n'], p['t'])
        for fld in sorted(F['writes'], key=lambda k: F['writes'][k]):
            pin(fid, f'o:s:{fld}', 'out', 'state', fld)
        for fld, line in F['pubs']:
            v = class_pubs.get(F['cls'], {}).get(fld)
            topics = resolve_topic(fid, v['topic']) if v else []
            if not topics:
                pin(fid, f'o:t:{fld}', 'out', 'topic', fld, note='publisher whose topic the scan could not resolve')
            if not v:  # resolve_topic reports its own failures; this is a publisher the scan never saw created
                problems.append(f'flow: {blocks[fid]["f"]}:{blocks[fid]["l"]} publishes on {fld}, created where the scan does not look')
            for topic in topics:
                pin(fid, f'o:t:{topic}', 'out', 'topic', topic, v['type'])
                for name, st in effective(fid, topic).items():
                    pub_of.setdefault(name, []).append((fid, f'o:t:{topic}', st))
        # the lines of this body where each pin acts, highlighted in the page's source view
        for pid, p in pins[fid].items():
            lines = set(F.get('at', {}).get(pid, []))
            if p['k'] == 'topic' and p['side'] == 'out':
                for fld, _ in F['pubs']:
                    v = class_pubs.get(F['cls'], {}).get(fld)
                    if pid == f'o:t:{fld}' or (v and pid[4:] in resolve_topic(fid, v['topic'])):
                        lines.update(F.get('at', {}).get(f'pub:{fld}', []))
            if lines:
                p['at'] = sorted(lines)

    def end(fid, pid, line, note=''):
        return [fid, pid if pid in pins.get(fid, {}) else '', line, note]

    def add(fid, pid, e):
        p = pins[fid].get(pid)
        if p is not None and e not in p['ends']:
            p['ends'].append(e)

    calls_of = {fid: [] for fid in blocks}
    callers_of = {fid: [] for fid in blocks}
    sites_of = {fid: [] for fid in blocks}

    # ---------------------------------------------------------------- call-site wiring
    for gid, G in fact_of.items():
        cl = G['calls']
        cids = [by_usr.get(c['usr']) for c in cl]

        def pname(cid, p):
            if cid is None:
                return None
            ps = fact_of[cid]['params']
            if isinstance(p, str):
                return p if any(x['n'] == p for x in ps) else None
            return ps[p]['n'] if p < len(ps) else None

        def map_sink(s):
            k = s['k']
            if k == 'arg':
                cid = cids[s['c']]
                nm = pname(cid, s['p'])
                if cid and nm:
                    return end(cid, f'i:p:{nm}', cl[s['c']]['l'], f"argument of {fact_of[cid]['name']}")
                return None
            if k == 'ret':
                return end(gid, 'o:r', 0, 'returned')
            if k == 'state':
                return end(gid, f"o:s:{s['n']}", 0, 'stored in member state')
            if k == 'out':
                return end(gid, f"o:p:{s['n']}", 0, 'written to an out-parameter')
            if k == 'pub':
                v = class_pubs.get(G['cls'], {}).get(s['f'])
                t = resolve_topic(gid, v['topic']) if v else []
                return end(gid, f'o:t:{t[0]}' if t else f"o:t:{s['f']}", 0, 'published')
            if k == 'use':
                return [gid, '', s['l'], 'used here']
            return None

        def map_origin(o, line):
            k = o['k']
            if k == 'param':
                return end(gid, f"i:p:{o['n']}", line, 'parameter of the caller')
            if k == 'state':
                return end(gid, f"i:s:{o['n']}", line, 'member state of the caller')
            if k in ('ret', 'out'):
                cid = cids[o['c']]
                if cid is None:
                    return None
                if k == 'ret':
                    return end(cid, 'o:r', cl[o['c']]['l'], f"returned by {fact_of[cid]['name']}")
                nm = pname(cid, o['p'])
                return end(cid, f'o:p:{nm}', cl[o['c']]['l'], f"out-parameter of {fact_of[cid]['name']}")
            return None

        for c, cid in zip(cl, cids):
            if cid is None or cid == gid:
                continue
            sites_of[gid].append([cid, c['l']])  # every call line, for the links in the source view
            if not any(x[0] == cid for x in calls_of[gid]):
                calls_of[gid].append([cid, c['l']])
            if not any(x[0] == gid for x in callers_of[cid]):
                callers_of[cid].append([gid, c['l']])
            for a in c['args']:
                nm = pname(cid, a['p'])
                if not nm:
                    continue
                ends = [e for e in (map_origin(o, c['l']) for o in a['o']) if e]
                if not ends:
                    ends = [[gid, '', c['l'], 'computed in the caller']]
                for e in ends:
                    add(cid, f'i:p:{nm}', e)
            for s in c['s']:
                e = map_sink(s)
                if e:
                    add(cid, 'o:r', e if e[2] else [e[0], e[1], c['l'], e[3]])
            for o in c.get('outs', []):
                nm = pname(cid, o['p'])
                for s in o['s']:
                    e = map_sink(s)
                    if e and nm:
                        add(cid, f'o:p:{nm}', e if e[2] else [e[0], e[1], c['l'], e[3]])

    # ---------------------------------------------------------------- member state wiring (per class)
    by_cls = {}
    for fid, F in fact_of.items():
        if F['cls']:
            by_cls.setdefault(F['cls'], []).append(fid)
    for cls, fids in by_cls.items():
        for fid in fids:
            F = fact_of[fid]
            for fld in F['reads']:
                for w in fids:
                    if fld in fact_of[w]['writes']:
                        add(fid, f'i:s:{fld}', end(w, f'o:s:{fld}', fact_of[w]['writes'][fld], 'writes it' + (' (this function)' if w == fid else '')))
            for fld in F['writes']:
                for r in fids:
                    if fld in fact_of[r]['reads']:
                        add(fid, f'o:s:{fld}', end(r, f'i:s:{fld}', fact_of[r]['reads'][fld],
                                                   'reads it' + (' (this function, on its next call)' if r == fid else '')))

        # a field only constructors write is configuration (declare_parameter and friends):
        # the page folds those pins into one so the data paths stand out
        writers = {}
        for fid in fids:
            for fld in fact_of[fid]['writes']:
                writers.setdefault(fld, []).append(fid)
        for fid in fids:
            for pid, p in pins[fid].items():
                if p['k'] == 'state' and writers.get(p['n']) and all(fact_of[w]['ctor'] for w in writers[p['n']]):
                    p['k'] = 'cfg'

    # ---------------------------------------------------------------- topic wiring (across nodes)
    def same_node(a, b):
        return bool(set(blocks[a]['nodes']) & set(blocks[b]['nodes']))

    for name, subs in sub_of.items():
        for sid, spid, sst in subs:
            for pid_, ppid, pst in pub_of.get(name, []):
                if same_node(pid_, sid):
                    continue
                st = sst or pst
                note = f'topic {name}' + (f" (remapped in {', '.join(st)})" if st else '')
                add(sid, spid, [pid_, ppid, 0, note])
                add(pid_, ppid, [sid, spid, 0, note])
    # every pin says something, even when nothing in the scanned code is at the other end
    for fid in blocks:
        cb = fid.endswith(':cb') or any(p['k'] in ('topic', 'trig') and p['side'] == 'in' for p in pins[fid].values())
        for p in pins[fid].values():
            if p['ends']:
                continue
            if p['k'] == 'topic':
                note = ('no publisher in the scanned code (a simulator bridge or a tool)' if p['side'] == 'in'
                        else 'no subscriber in the scanned code (the simulator, RViz or a recorder)')
            elif p['k'] == 'trig':
                note = p.get('note', 'run by the executor')
            elif p['k'] == 'param' and p['side'] == 'in':
                note = 'called by ROS (a callback)' if cb else 'no caller in the scanned code'
            elif p['k'] in ('state', 'cfg') and p['side'] == 'in':
                note = 'never written in the scanned code (initial value)'
            elif p['k'] in ('state', 'cfg'):
                note = 'not read by any function of the class'
            elif p['k'] == 'ret':
                note = 'not used by a caller in the scanned code' if callers_of[fid] else 'no caller in the scanned code'
            else:
                note = 'not used afterwards in the scanned code'
            p['ends'].append(['', '', 0, note])

    order = {'trig': 0, 'topic': 1, 'param': 2, 'ret': 0, 'state': 3, 'cfg': 4}
    for fid, b in blocks.items():
        b['pins'] = sorted(pins[fid].values(), key=lambda p: (p['side'], order[p['k']]))
        b['calls'] = calls_of[fid]
        b['sites'] = sites_of[fid]
        b['callers'] = callers_of[fid]
        if b.get('x') and fid.endswith(':cb'):
            b['d'] = 'Callback lambda: a block of its own, listed under the function that registers it.'
    n_wired = sum(1 for b in blocks.values() for p in b['pins'] if p['ends'])
    log(f'flow: {len(blocks)} blocks, {sum(len(b["pins"]) for b in blocks.values())} pins ({n_wired} wired)')
    missing = [f"{f}::{it['n']}" for f, v in files.items() for it in v['items']
               if it['k'] == 'fn' and f"{f}:{it['l']}" not in blocks]
    if missing:
        problems.append(f'flow: {len(missing)} listed function(s) without a block: ' + ', '.join(missing[:8]))
    return blocks, problems
