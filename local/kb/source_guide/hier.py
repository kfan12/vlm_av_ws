"""hier.py - the layered model of the code base for the source guide's model view, like a
Simulink model: every level is a diagram of blocks joined by signal wires, and clicking a block
opens the level inside it, down to functions that call no other scanned function.

  system    the node groups, plus the simulator, the EKF and the speed script; wires are topics
  group     the nodes of one group; wires are topics, the group's own inports and outports are
            the topics that cross its border
  node      the node's entry points (subscription and timer callbacks, the constructor, main);
            wires are topics and the member state one entry point writes and another reads
  function  the functions it calls, plus "inline code" for its own statements; wires are
            arguments and return values (from flow.py's call-site wiring), member state handed
            from one call to the next, and the topics they publish

A level is {kind, title, kids, ins, outs, e}. kids are {id, k, n, s, st}: k is group, node, fn,
body or ext, st the setups the kid runs in (None: every setup). ins and outs are the level's own
border ports {id, n, k, t, st}. An edge is {s, sp, d, dp, k, sig}: source and destination kid id
('' for a border port, whose id is then sp or dp), the port on each kid (None: one port per edge,
labelled from its signals), the wire kind (topic, param, state, cfg, trig) and its signals
[[name, setups or None]].
"""
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(WS, 'local', 'kb', 'architecture'))
import layout as Lo  # noqa: E402  (launch remaps and the nodes the code scan cannot see)

SETUP_ALIAS = {'acc_ot': 'overtake'}  # layout.py's name for the overtake setup


def _norm(t):
    return t if t.startswith('/') else '/' + t


def _st(xs):
    return sorted({SETUP_ALIAS.get(s, s) for s in xs})


def _meet(a, b):
    """setups where both ends exist; None means unrestricted"""
    if a is None:
        return b
    if b is None:
        return a
    return sorted(set(a) & set(b))


def _join(a, b):
    if a is None or b is None:
        return None
    return sorted(set(a) | set(b))


def build(blocks, src_nodes, groups, node_setups, log=print):
    """blocks: flow.py's blocks; src_nodes: extracted.json nodes; groups: [(group, [node])];
    node_setups: node -> [setup] (empty: started by hand or offline). Returns (levels, problems,
    {topics, parties}): the topic directory the hover cards read."""
    problems = []
    H = {}
    short = lambda n: n.split('::')[-1] if '::' in n else n.split('.')[-1]

    # ---------------------------------------------------------------- transitive interface per function
    pins = {fid: {p['id']: p for p in b['pins']} for fid, b in blocks.items()}
    calls = {fid: list(dict.fromkeys(c for c, _ in b['calls'] if c in blocks and c != fid)) for fid, b in blocks.items()}
    field_kind = {}  # (cls, field) -> 'cfg' | 'state'
    for fid, b in blocks.items():
        for p in b['pins']:
            if p['k'] in ('state', 'cfg') and b.get('cls'):
                k = (b['cls'], p['n'])
                if field_kind.get(k) != 'state':
                    field_kind[k] = p['k']

    memo = {}

    def iface(fid, stack=()):
        """(reads, writes, pubs): member fields of fid's class read and written by fid and every
        same-class function it calls, and every topic published below it"""
        if fid in memo:
            return memo[fid]
        b = blocks[fid]
        reads = {p['n'] for p in b['pins'] if p['side'] == 'in' and p['k'] in ('state', 'cfg')}
        writes = {p['n'] for p in b['pins'] if p['side'] == 'out' and p['k'] in ('state', 'cfg')}
        pubs = {p['n'] for p in b['pins'] if p['side'] == 'out' and p['k'] == 'topic' and p['n'].startswith('/')}
        for c in calls[fid]:
            if c in stack:
                continue
            r, w, t = iface(c, stack + (fid,))
            if b.get('cls') and blocks[c].get('cls') == b['cls']:
                reads |= r
                writes |= w
            pubs |= t
        if not stack:
            memo[fid] = (reads, writes, pubs)
        return reads, writes, pubs

    def fkind(fid, f):
        return field_kind.get((blocks[fid].get('cls'), f), 'state')

    def edge(E, s, sp, d, dp, k, names, st=None):
        """add a wire, merging signals into an existing wire between the same two ports"""
        for x in E:
            if x['s'] == s and x['sp'] == sp and x['d'] == d and x['dp'] == dp and x['k'] == k:
                for n in names:
                    if n not in [y[0] for y in x['sig']]:
                        x['sig'].append([n, st])
                return
        E.append({'s': s, 'sp': sp, 'd': d, 'dp': dp, 'k': k, 'sig': [[n, st] for n in names]})

    def topic_label(p):
        return p['n'] + (' · ' + ', '.join(p['topics']) if p.get('topics') and p['n'] not in p['topics'] else '')

    # ---------------------------------------------------------------- function levels
    def fn_level(G):
        b = blocks[G]
        kids = calls[G]
        kidset = set(kids)
        sites = {(c, l) for c, l in b.get('sites', b['calls'])}
        E = []
        BODY = '@' + G
        body_used = False
        ins, outs = [], []

        def port(arr, pid, n, k, t=''):
            if not any(x['id'] == pid for x in arr):
                arr.append({'id': pid, 'n': n, 'k': k, 't': t})

        # the level's border: this function's own parameters, trigger and topic, its return and
        # out-parameters, and (from the whole subtree) member state and published topics
        for p in b['pins']:
            if p['side'] == 'in' and p['k'] in ('param', 'topic', 'trig'):
                port(ins, p['id'], topic_label(p) if p['k'] == 'topic' else p['n'], p['k'], p.get('t', ''))
            elif p['side'] == 'out' and p['k'] in ('ret', 'param'):
                port(outs, p['id'], 'return' if p['k'] == 'ret' else p['n'], 'param', p.get('t', ''))
        reads, writes, pubs = iface(G)
        for t in sorted(pubs):
            port(outs, 'o:t:' + t, t, 'topic')

        # member-state events (line, read before write, r|w, field, kid, port), resolved below
        ev, arg_at, store_at = [], set(), set()
        first = {}
        for c, l in sorted(sites, key=lambda x: x[1]):
            first.setdefault(c, l)

        # arguments: where each callee's parameters come from at its call sites inside G
        for C in kids:
            for p in blocks[C]['pins']:
                if p['side'] != 'in' or p['k'] not in ('param', 'topic'):
                    continue
                for e in p['ends']:
                    fid, pid, line = e[0], e[1], e[2]
                    if fid == G:
                        if pid.startswith(('i:p:', 'i:trig')) and pid in pins[G]:
                            edge(E, '', pid, C, p['n'], 'param', [pins[G][pid]['n']])
                        elif pid.startswith('i:s:'):
                            ev.append((line, 0, 'r', pid[4:], C, p['n']))  # a member field passed as the argument
                            arg_at.add((pid[4:], line))
                        elif (C, line) in sites:
                            body_used = True
                            edge(E, BODY, 'values', C, p['n'], 'param', [p['n']])
                    elif fid in kidset and (pid == 'o:r' or pid.startswith('o:p:')):
                        if (fid, line) in sites:
                            edge(E, fid, 'return' if pid == 'o:r' else pid[4:], C, p['n'], 'param', [p['n']])
            # results: where each callee's return value and out-parameters go inside G
            for p in blocks[C]['pins']:
                if p['side'] != 'out' or p['k'] not in ('ret', 'param'):
                    continue
                sp = 'return' if p['k'] == 'ret' else p['n']
                for e in p['ends']:
                    if e[0] != G:
                        continue
                    pid = e[1]
                    if pid in ('o:r',) or pid.startswith('o:p:'):
                        edge(E, C, sp, '', pid, 'param', [sp])
                    elif pid.startswith('o:t:'):
                        port(outs, pid, pid[4:], 'topic')
                        edge(E, C, sp, '', pid, 'topic', [pid[4:]])
                    elif pid.startswith('o:s:'):
                        ev.append((e[2], 1, 'w', pid[4:], C, sp))  # G stores the result in a member field
                        store_at.add((pid[4:], e[2]))
                    elif (C, e[2]) in sites:
                        body_used = True
                        edge(E, C, sp, BODY, 'uses', 'param', [sp])

        # member state of G's class, in line order: a read gets the value of the last earlier write
        # inside G (a callee storing it, a same-class callee writing it, or G's own statement),
        # otherwise the value found on entry (the state inport); the last write leaves through the
        # state outport. Configuration (fields only constructors write) always comes from the inport.
        cls = b.get('cls')
        same = lambda C: bool(cls) and blocks[C].get('cls') == cls
        kid_if = {C: iface(C) if same(C) else (set(), set(), iface(C)[2]) for C in kids}
        for C in kids:
            for f in sorted(kid_if[C][0]):  # sorted: set order changes between runs
                ev.append((first.get(C, b['l']), 0, 'r', f, C, None))
            for f in sorted(kid_if[C][1]):
                ev.append((first.get(C, b['l']), 1, 'w', f, C, None))
        for p in b['pins']:
            if p['k'] not in ('state', 'cfg'):
                continue
            f = p['n']
            if p['side'] == 'in':
                for ln in p.get('at') or [b['l']]:
                    if (f, ln) not in arg_at:
                        ev.append((ln, 0, 'r', f, BODY, None))
            else:
                for ln in p.get('at') or [b['e']]:
                    if (f, ln) not in store_at:
                        ev.append((ln, 1, 'w', f, BODY, None))
        last = {}
        for line, _, rw, f, C, pt in sorted(ev, key=lambda x: (x[0], x[1])):
            k = fkind(G, f)
            bus = 'config' if k == 'cfg' else 'state'
            if C == BODY:
                body_used = True
            if rw == 'r':
                w = last.get(f)
                if w and k == 'state' and w[0] != C:
                    edge(E, w[0], w[1] or bus, C, pt or bus, k, [f])
                elif not w or k != 'state':
                    port(ins, 'i:' + bus, bus, k)
                    edge(E, '', 'i:' + bus, C, pt or bus, k, [f])
            else:
                last[f] = (C, pt)
        for f, (C, pt) in sorted(last.items()):
            k = fkind(G, f)
            bus = 'config' if k == 'cfg' else 'state'
            port(outs, 'o:' + bus, bus, k)
            edge(E, C, pt or bus, '', 'o:' + bus, k, [f])
        # topics published below each callee, and by G's own statements
        for C in kids:
            for t in sorted(kid_if[C][2]):
                edge(E, C, t, '', 'o:t:' + t, 'topic', [t])
        for p in b['pins']:
            if p['side'] == 'out' and p['k'] == 'topic' and p['n'].startswith('/'):
                body_used = True
                edge(E, BODY, p['n'], '', 'o:t:' + p['n'], 'topic', [p['n']])
        # whatever G returns or passes by reference that no callee produced comes from its own code
        for o in outs:
            if o['k'] == 'param' and not any(x['d'] == '' and x['dp'] == o['id'] for x in E):
                body_used = True
                edge(E, BODY, o['n'], '', o['id'], 'param', [o['n']])
        # inputs no callee takes are used by G's own statements
        for i in ins:
            if i['k'] in ('param', 'topic') and not any(x['s'] == '' and x['sp'] == i['id'] for x in E):
                body_used = True
                edge(E, '', i['id'], BODY, i['n'].split(' · ')[0], i['k'] if i['k'] == 'topic' else 'param', [i['n'].split(' · ')[0]])
        K = [{'id': C, 'k': 'fn', 'n': blocks[C]['n'], 's': f"{os.path.basename(blocks[C]['f'])} L{blocks[C]['l']}", 'st': None} for C in kids]
        if body_used:
            K.insert(0, {'id': BODY, 'k': 'body', 'n': 'inline code', 's': f"the statements of {short(b['n'])}", 'st': None, 'of': G})
        return {'kind': 'fn', 'title': b['n'], 'sub': f"{b['f']} L{b['l']}-{b['e']}", 'kids': K, 'ins': ins, 'outs': outs, 'e': E}

    for fid in blocks:
        if calls[fid]:
            H[fid] = fn_level(fid)

    # ---------------------------------------------------------------- per node: its topics per setup
    remaps = {}
    for n, a, bb, st in Lo.REMAPS:
        remaps.setdefault((n, _norm(a)), []).append((_norm(bb), _st(st)))

    def effective(node, topic):
        """[(name, setups or None)] after the launch remaps; a topic the node only uses in some
        setups (layout.py ONLY_IN: chosen by a parameter at runtime) is restricted to them"""
        only = Lo.ONLY_IN.get((node, topic))
        own = _meet(node_setups.get(node) or None, _st(only) if only else None)
        out, taken = [], set()
        for to, st in remaps.get((node, topic), []):
            s = _meet(own, st)
            if s:
                out.append((to, s))
            taken |= set(st)
        rest = None if own is None and not taken else sorted(set(own or []) - taken) if own is not None else None
        if rest is None or rest:
            out.insert(0, (topic, rest))
        return out

    def node_roots(N):
        own = set(src_nodes[N]['files'])
        roots = []
        for fid, b in blocks.items():
            if b['f'] not in own or N not in b['nodes']:
                continue
            inn = [c for c, _ in b['callers'] if c in blocks and N in blocks[c]['nodes']]
            if inn:
                continue
            trig = any(p['side'] == 'in' and p['k'] in ('topic', 'trig') for p in b['pins'])
            # a function of a shared header that no function of this node calls is not part of it
            if trig or len(b['nodes']) == 1:
                roots.append(fid)
        return sorted(roots, key=lambda f: (0 if blocks[f].get('ctor') or short(blocks[f]['n']) in ('main', '__init__') else 1, blocks[f]['f'], blocks[f]['l']))

    node_pub, node_sub, node_lv = {}, {}, {}
    for N in src_nodes:
        roots = node_roots(N)
        E, ins, outs = [], [], []
        subs, pubs_all = {}, {}

        def port(arr, pid, n, k, t=''):
            if not any(x['id'] == pid for x in arr):
                arr.append({'id': pid, 'n': n, 'k': k, 't': t})

        def remap_note(t):
            alt = [f'{to} in {", ".join(st)}' for to, st in effective(N, t) if to != t]
            return ('remapped: ' + '; '.join(alt)) if alt else ''

        # a name ending in '/' is completed with the node's name (debug_tap's /debug/<node name>)
        full = lambda t: t + N if t.endswith('/') else t  # noqa: E731
        ifs = {R: iface(R) for R in roots}
        for R in roots:
            for p in blocks[R]['pins']:
                if p['side'] == 'in' and p['k'] == 'topic':
                    for t in map(full, p.get('topics', [p['n']])):
                        subs[t] = 1
                        port(ins, 'i:t:' + t, t, 'topic', remap_note(t))
                        edge(E, '', 'i:t:' + t, R, t, 'topic', [t])
                elif p['side'] == 'in' and p['k'] == 'trig':
                    port(ins, 'i:timer', 'timer', 'trig', 'run by the executor')
                    edge(E, '', 'i:timer', R, 'timer', 'trig', [p.get('note', 'timer')])
            for t in sorted(map(full, ifs[R][2])):
                pubs_all[t] = 1
                port(outs, 'o:t:' + t, t, 'topic', remap_note(t))
                edge(E, R, t, '', 'o:t:' + t, 'topic', [t])
        # member state between entry points: one writes it, another reads it on its next run
        for A in roots:
            for Bk in roots:
                if A == Bk or blocks[A].get('cls') != blocks[Bk].get('cls') or not blocks[A].get('cls'):
                    continue
                shared = sorted(ifs[A][1] & ifs[Bk][0])
                for f in shared:
                    k = fkind(A, f)
                    edge(E, A, 'config' if k == 'cfg' else 'state', Bk, 'config' if k == 'cfg' else 'state', k, [f])
        K = [{'id': R, 'k': 'fn', 'n': blocks[R]['n'], 's': f"{os.path.basename(blocks[R]['f'])} L{blocks[R]['l']}", 'st': None} for R in roots]
        node_lv[N] = {'kind': 'node', 'title': N, 'sub': src_nodes[N]['package'], 'kids': K, 'ins': ins, 'outs': outs, 'e': E}
        node_sub[N] = list(subs)
        node_pub[N] = list(pubs_all)
        if not roots:
            problems.append(f'model: node {N} has no entry point')
    for N, lv in node_lv.items():
        H['n:' + N] = lv

    # ---------------------------------------------------------------- graph of nodes and externals
    # parties: every node and every external; each with (effective topic, setups) it publishes and subscribes
    parties = {}
    for N in src_nodes:
        own = node_setups.get(N) or None
        parties['n:' + N] = {'pub': [x for t in node_pub[N] for x in effective(N, t)],
                             'sub': [x for t in node_sub[N] for x in effective(N, t)]
                             # inputs only a setup's own config adds (layout.py EXTRA_SUBS)
                             + [(e.split()[0], _st(st)) for e, st in Lo.EXTRA_SUBS.get(N, [])], 'st': own}
    ext_meta = {}
    for xid, ext in Lo.EXTERNAL.items():
        pub, sub = [], []
        for e, st in ext.get('pub', []):
            pub.append((e.split()[0], _st(st)))
        for e, st in ext.get('sub', []):
            sub.append((e.split()[0], _st(st)))
        for path, st in ext.get('bridges', []):
            for br in yaml.safe_load(open(os.path.join(WS, path))):
                (pub if br['direction'] == 'GZ_TO_ROS' else sub).append((br['ros_topic_name'], _st(st)))
        if ext.get('ekf_config'):
            cfg = yaml.safe_load(open(os.path.join(WS, ext['ekf_config'])))
            p = next(iter(cfg.values()))['ros__parameters']
            for k in ('odom0', 'imu0', 'twist0', 'pose0'):
                if k in p:
                    sub.append((p[k], _st(Lo.SETUPS)))
        stx = sorted({s for _, st in pub + sub for s in st})
        parties['x:' + xid] = {'pub': pub, 'sub': sub, 'st': stx}
        lo = Lo.NODES.get(xid, {})
        ext_meta['x:' + xid] = {'n': lo.get('t', xid), 's': ext['pkg'], 'd': ext['d']}

    links = []  # (pub party, sub party, topic, setups)
    for a, A in parties.items():
        for t, sa in A['pub']:
            hit = False
            for c, Cp in parties.items():
                if c == a:
                    continue
                for t2, sc in Cp['sub']:
                    if t2 != t:
                        continue
                    st = _meet(sa, sc)
                    if st is not None and not st:
                        continue
                    links.append((a, c, t, st))
                    hit = True
            if not hit:
                links.append((a, 'x:sink', t, sa))
    for c, Cp in parties.items():
        for t, sc in Cp['sub']:
            if not any(lk[1] == c and lk[2] == t for lk in links):
                links.append(('x:tools', c, t, sc))
    ext_meta['x:sink'] = {'n': 'RViz, recorders, tools', 's': 'no subscriber in the scanned code',
                          'd': 'Topics nothing in the scanned code subscribes to: debug and visualisation outputs read by RViz, '
                               'the recorders and the analysis tools.'}
    ext_meta['x:tools'] = {'n': 'scripts and tools', 's': 'no publisher in the scanned code',
                           'd': 'Topics nothing in the scanned code publishes: started by hand, by a scenario script, or by a tool.'}

    group_of = {'n:' + n: g for g, names in groups for n in names}
    for x in ext_meta:
        group_of[x] = x

    # a node no launch file starts (a scenario tool, an offline program) is drawn in the
    # all-setups view only: its kid setups are [] while its wires stay unrestricted
    def kid_st(n):
        return node_setups.get(n) or []

    def group_st(g):
        return sorted({s for gg, names in groups if gg == g for n in names if n in src_nodes for s in kid_st(n)})

    # system: one wire per pair of groups, carrying every topic between them
    E = []
    gid = lambda p: 'g:' + group_of[p] if p.startswith('n:') else p
    for a, c, t, st in links:
        if a not in group_of or c not in group_of:
            continue
        ga, gc = gid(a), gid(c)
        if ga == gc:
            continue
        edge(E, ga, None, gc, None, 'topic', [t], st)
        # a topic can reach one group under two setups lists (two publishers): widen
        for x in E:
            if x['s'] == ga and x['d'] == gc:
                for y in x['sig']:
                    if y[0] == t and y[1] != st:
                        y[1] = _join(y[1], st)
    used = {x['s'] for x in E} | {x['d'] for x in E}
    K = [{'id': 'g:' + g, 'k': 'group', 'n': g, 's': ', '.join(names), 'st': group_st(g)} for g, names in groups]
    K += [{'id': x, 'k': 'ext', 'n': m['n'], 's': m['s'], 'd': m['d'], 'st': parties.get(x, {}).get('st')} for x, m in ext_meta.items() if x in used]
    H['sys'] = {'kind': 'system', 'title': 'vlm_av_ws', 'sub': 'the whole stack', 'kids': K, 'ins': [], 'outs': [], 'e': E}

    # groups: the nodes of one group, one wire per topic; topics crossing the border are its ports
    for g, names in groups:
        E, ins, outs = [], [], []
        mem = {'n:' + n for n in names}

        def border(arr, pid, n, st, frm):
            for x in arr:
                if x['id'] == pid:
                    x['st'] = _join(x['st'], st)
                    if frm not in x['t']:
                        x['t'] += ', ' + frm
                    return
            arr.append({'id': pid, 'n': n, 'k': 'topic', 't': frm, 'st': st})

        def pname(p):
            return p[2:] if p.startswith('n:') else ext_meta[p]['n'] if p in ext_meta else p

        for a, c, t, st in links:
            if a in mem and c in mem:
                edge(E, a, t, c, t, 'topic', [t], st)
            elif c in mem:
                border(ins, 'i:t:' + t, t, st, 'from ' + pname(a))
                edge(E, '', 'i:t:' + t, c, t, 'topic', [t], st)
            elif a in mem:
                border(outs, 'o:t:' + t, t, st, 'to ' + pname(c))
                edge(E, a, t, '', 'o:t:' + t, 'topic', [t], st)
        K = [{'id': 'n:' + n, 'k': 'node', 'n': n, 's': src_nodes[n]['package'], 'st': kid_st(n)} for n in names if n in src_nodes]
        H['g:' + g] = {'kind': 'group', 'title': g, 'sub': f'{len(K)} node' + ('s' if len(K) != 1 else ''), 'kids': K, 'ins': ins, 'outs': outs, 'e': E}

    # topic directory for the hover cards: every topic with its publishers and subscribers (node or
    # external party, setups), after the launch remaps, and a display name per party
    topics = {}
    for pid, P in parties.items():
        for side in ('pub', 'sub'):
            for t, st in P[side]:
                row = topics.setdefault(t, {'pub': [], 'sub': []})[side]
                if not any(r[0] == pid and r[1] == st for r in row):
                    row.append([pid, st])
    party_names = {pid: (pid[2:] if pid.startswith('n:') else ext_meta[pid]['n']) for pid in parties}

    n_e = sum(len(v['e']) for v in H.values())
    log(f'model: {len(H)} levels ({sum(1 for k in H if k not in ("sys",) and not k.startswith(("g:", "n:")))} function levels), {n_e} wires')
    return H, problems, {'topics': dict(sorted(topics.items())), 'parties': party_names}
