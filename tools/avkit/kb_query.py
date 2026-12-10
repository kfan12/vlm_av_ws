#!/usr/bin/env python3
"""Answer questions about the code from local/kb/kb_data.json (written by local/kb/source_guide/build.sh):
which node publishes a topic in a setup, who calls a function, what a parameter is set to, which
functions write a member field. Answers are short text with file:line references, or JSON with --json.

  kb_query.py status                         when the data was built and which sources changed since
  kb_query.py node NODE [--setup S]          role, trigger, cycle, entry points, topics, parameter count
  kb_query.py topic TOPIC [--setup S]        type, description, publishers and subscribers with functions
  kb_query.py fn FUNCTION                    the function's card; FUNCTION is a name (tick, AebNode::tick),
                                             an id (file:line) or file:LINE for the function around a line
  kb_query.py callers FUNCTION [--depth N]   who calls it, N levels up (default 1)
  kb_query.py callees FUNCTION [--depth N]   what it calls, N levels down (default 1)
  kb_query.py param NAME [--node N] [--setup S]   value per setup, where it comes from, who reads it
  kb_query.py field NAME                     Class::field or field: comment, writers, readers, parameter
  kb_query.py route FROM TO [--setup S]      the topic chain from node FROM to node TO (shortest)
  kb_query.py search TEXT                    names and descriptions of nodes, functions, topics, params

A name that matches several things lists them and exits 2; repeat with a longer name or the id.
Every answer warns on stderr when a source file changed after the data was built: line numbers
and wiring may then be off, so rebuild first (bash local/kb/source_guide/build.sh).
Exit codes: 0 answered, 1 nothing found, 2 ambiguous, 3 no data file.
"""
import argparse
import hashlib
import json
import os
import re
import sys
from collections import deque

WS = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
DATA = os.environ.get('KB_QUERY_DATA') or os.path.join(WS, 'local', 'kb', 'kb_data.json')  # override: tests
SETUPS = ['vlm', 'aeb', 'lidar', 'acc', 'overtake']


class Ambiguous(Exception):
    pass


def load():
    if not os.path.exists(DATA):
        sys.stderr.write(f'no {os.path.relpath(DATA, WS)}: run bash local/kb/source_guide/build.sh\n')
        sys.exit(3)
    return json.load(open(DATA, encoding='utf-8'))


def stale(d):
    """source files whose content changed since the build (missing ones included)"""
    out = []
    for f, h in d['sources'].items():
        p = os.path.join(WS, f)
        if not os.path.exists(p):
            out.append(f + ' (deleted)')
        elif hashlib.sha1(open(p, 'rb').read()).hexdigest()[:12] != h:
            out.append(f)
    return out


def warn_stale(d):
    s = stale(d)
    if s:
        sys.stderr.write(f'warning: {len(s)} source file(s) changed since kb_data.json was built ({d["built"]}, {d["head"]}): '
                         + ', '.join(s[:5]) + (' ...' if len(s) > 5 else '')
                         + '\n  line numbers and wiring may be off; rebuild: bash local/kb/source_guide/build.sh\n')


def on(st, setup):
    """setups is None (unrestricted), [] (no setup: started by hand) or a list"""
    return setup is None or st is None or setup in st


def st_text(st):
    if st is None:
        return 'all setups'
    if not st:
        return 'no setup (by hand / offline)'
    return 'all setups' if set(st) >= set(SETUPS) else ', '.join(st)


def ref(d, fid):
    f = d['functions'].get(fid)
    if not f:
        return fid
    return f"{f['name']}  {f['file']}:{f['lines'][0]}"


def find_fn(d, q):
    """function ids matching q: an id, file:LINE inside a function, or a name (full or ::-suffix)"""
    F = d['functions']
    if q in F:
        return [q]
    m = re.match(r'^(.+):(\d+)$', q)
    if m and any(f['file'] == m.group(1) for f in F.values()):
        line = int(m.group(2))
        inside = [fid for fid, f in F.items() if f['file'] == m.group(1) and f['lines'][0] <= line <= f['lines'][1]]
        return sorted(inside, key=lambda x: F[x]['lines'][1] - F[x]['lines'][0])[:1]  # the innermost
    exact = [fid for fid, f in F.items() if f['name'] == q]
    if exact:
        return exact
    suffix = [fid for fid, f in F.items() if re.split(r'::|\.', f['name'])[-1] == q or f['name'].endswith('::' + q) or f['name'].endswith('.' + q)]
    if suffix:
        return suffix
    return [fid for fid, f in F.items() if q.lower() in f['name'].lower()]


def one_fn(d, q):
    hits = find_fn(d, q)
    if len(hits) > 1:
        rows = ['  ' + ref(d, h) + ('' if ref(d, h).endswith(h) else f'   (id {h})') for h in hits]
        raise Ambiguous('\n'.join([f'several functions match "{q}":'] + rows))
    return hits[0] if hits else None


def find_key(keys, q, what):
    keys = list(keys)
    if q in keys:
        return q
    hits = [k for k in keys if k.endswith(q)] or [k for k in keys if q.lower() in k.lower()]
    if len(hits) > 1:
        raise Ambiguous(f'several {what}s match "{q}":\n' + '\n'.join('  ' + h for h in hits))
    return hits[0] if hits else None


def wrap(label, text, width=100):
    """label, then the text indented under it"""
    if not text:
        return []
    words, lines, cur = text.split(), [], ''
    for w in words:
        if len(cur) + len(w) + 1 > width:
            lines.append(cur)
            cur = w
        else:
            cur = (cur + ' ' + w).strip()
    lines.append(cur)
    return [f'{label}{lines[0]}'] + ['  ' + x for x in lines[1:]]


# ---------------------------------------------------------------- commands
def cmd_status(d, a):
    s = stale(d)
    out = {'built': d['built'], 'head': d['head'], 'nodes': len(d['nodes']), 'functions': len(d['functions']),
           'topics': len(d['topics']), 'fields': len(d['fields']), 'sources': len(d['sources']), 'stale': s}
    if a.json:
        return out
    lines = [f"built {d['built']} at {d['head']}: {out['nodes']} nodes, {out['functions']} functions, {out['topics']} topics, "
             f"{out['fields']} member fields, from {out['sources']} source files"]
    lines.append('fresh: no source changed since the build' if not s else
                 f'STALE: {len(s)} source file(s) changed since the build; rebuild: bash local/kb/source_guide/build.sh\n  ' + '\n  '.join(s))
    return lines


def cmd_node(d, a):
    n = find_key(d['nodes'], a.name, 'node')
    if not n:
        return None
    N = d['nodes'][n]
    T = d['topics']

    def tl(ts, side):
        out = []
        for t in ts:
            rows = [e for e in T[t][side] if e['by'] == n and on(e['setups'], a.setup)]
            if rows:
                st = sorted({s for e in rows for s in (e['setups'] or [])}) if all(e['setups'] is not None for e in rows) else None
                out.append((t, st))
        return out
    subs, pubs = tl(N['subscribes'], 'subscribers'), tl(N['publishes'], 'publishers')
    if a.json:
        return {n: {**N, 'subscribes': subs, 'publishes': pubs}}
    lines = [f"{n}  ({N['package']})  runs in: {st_text(N['setups']) if N['setups'] else N['setups_text']}"]
    lines += wrap('role: ', N['role']) + wrap('runs on: ', N['trigger'])
    if N['cycle']:
        lines.append('one cycle:')
        for i, c in enumerate(N['cycle'], 1):
            lines += wrap(f'  {i}. {c["step"]}: ', c['what'])
    lines.append('entry points:')
    lines += ['  ' + ref(d, f) for f in N['entry_points']]
    peer = lambda t, side: sorted({e['by'] for e in T[t][side] if e['by'] != n and on(e['setups'], a.setup)})  # noqa: E731

    def row(t, st, arrow, others):
        only = f'  ({st_text(st)})' if st and set(st) != set(N['setups']) else ''
        return f"  {t}  [{T[t]['type']}]{only}  {arrow} {others}"
    lines.append('subscribes:')
    lines += [row(t, st, '<-', ', '.join(peer(t, 'publishers')) or 'no publisher in the code') for t, st in subs]
    lines.append('publishes:')
    lines += [row(t, st, '->', ', '.join(peer(t, 'subscribers')) or 'no subscriber in the code (RViz, recorders, tools)') for t, st in pubs]
    lines.append(f"parameters: {len(N['parameters'])} (kb_query.py param NAME --node {n})")
    lines.append('files: ' + ', '.join(N['files']))
    return lines


def cmd_topic(d, a):
    t = find_key(d['topics'], a.name, 'topic')
    if not t:
        return None
    T = d['topics'][t]
    if a.json:
        return {t: T}
    lines = [f"{t}  [{T['type']}]"] + wrap('  ', T['description'] or '(no description in descriptions.py TOPICS)')
    for side, label in (('publishers', 'published by'), ('subscribers', 'subscribed by')):
        rows = [e for e in T[side] if on(e['setups'], a.setup)]
        why = ' (a script, a tool or by hand)' if side == 'publishers' else ' (RViz, recorders, tools)'
        lines.append(f'{label}:' + ('' if rows else ' nothing in the scanned code' + why))
        for e in rows:
            lines.append(f"  {e['by']}  ({st_text(e['setups'])})" + ('  outside the scanned code' if e.get('external') else ''))
            lines += ['      ' + ref(d, f) for f in e.get('functions', [])]
    return lines


def fn_lines(d, fid):
    f = d['functions'][fid]
    lines = [f"{f['name']}  {f['file']}:{f['lines'][0]}-{f['lines'][1]}" + (f"  (in {', '.join(f['nodes'])})" if f['nodes'] else '')]
    lines += wrap('  ', f.get('summary', ''))
    lines += wrap('  ', f.get('details', ''))
    if f.get('trigger'):
        lines.append(f"trigger: {f['trigger']}")
    for name, x in f.get('args', {}).items():
        lines += wrap(f"arg {name}{' (out)' if x.get('out') else ''}{' : ' + x['type'] if x.get('type') else ''}: ", x.get('doc', ''))\
            or [f"arg {name}{' : ' + x['type'] if x.get('type') else ''}"]
    if f.get('returns'):
        r = f['returns']
        head = 'returns' + (' ' + r['type'] if r.get('type') else '')
        lines += wrap(head + ': ', r.get('doc', '')) or [head]
    for k in ('subscribes', 'publishes', 'reads', 'writes'):
        if f.get(k):
            lines += wrap(f'{k}: ', ', '.join(f[k]))
    lines.append('called by:' + ('' if f['callers'] else ' nothing in the scanned code (an entry point, or called by ROS)'))
    lines += ['  ' + ref(d, c) for c in f['callers']]
    lines.append('calls:' + ('' if f['calls'] else ' no scanned function'))
    lines += ['  ' + ref(d, c) for c in f['calls']]
    return lines


def cmd_fn(d, a):
    fid = one_fn(d, a.name)
    if not fid:
        return None
    return {fid: d['functions'][fid]} if a.json else fn_lines(d, fid)


def cmd_calls(d, a, key):
    fid = one_fn(d, a.name)
    if not fid:
        return None
    seen, tree = {fid}, []

    def walk(f, depth, indent):
        for c in d['functions'][f][key]:
            again = c in seen
            tree.append((indent, c, again))
            if not again and depth > 1:
                seen.add(c)
                walk(c, depth - 1, indent + 1)
            seen.add(c)
    walk(fid, a.depth, 1)
    if a.json:
        return {'function': fid, key: [{'depth': i, 'id': c} for i, c in tree]}
    lines = [ref(d, fid), ('called by' if key == 'callers' else 'calls') + (':' if tree else ': nothing in the scanned code')]
    lines += ['  ' * i + ref(d, c) + ('  (above)' if again else '') for i, c, again in tree]
    return lines


def cmd_param(d, a):
    rows = []
    for n, N in d['nodes'].items():
        if a.node and n != a.node:
            continue
        for p in N['parameters']:
            if p['name'] == a.name or a.name.lower() in p['name'].lower():
                rows.append((n, p))
    exact = [r for r in rows if r[1]['name'] == a.name]
    rows = exact or rows
    if not rows:
        return None
    if a.json:
        return [{'node': n, **p} for n, p in rows]
    lines = []
    for n, p in rows:
        lines.append(f"{n}: {p['name']}  default {p['default']}  declared {p['declared']}" + (f"  -> member {p['field']}" if p.get('field') else ''))
        if p.get('note'):
            lines += wrap('  ', p['note'])
        for s, v in p['values'].items():
            if a.setup and s != a.setup:
                continue
            src = f"   from {v['from']}" if v['from'] else ''
            lines.append(f"  {s:9s} {v['value']}{src}" + ('   (overrides the default)' if v['overrides_default'] else ''))
        if p.get('sync'):
            lines.append(f"  duplicated by hand: must equal {p['sync']['owner']} ({p['sync']['rule']} = {p['sync']['value']}); scripts/check_param_sync.sh")
        if p['readers']:
            lines.append('  declared in / read by:')
            lines += ['    ' + ref(d, r) for r in p['readers']]
    return lines


def cmd_field(d, a):
    F = d['fields']
    keys = [a.name] if a.name in F else [k for k in F if k.split('::')[-1] == a.name] or [k for k in F if a.name.lower() in k.lower()]
    if not keys:
        return None
    if len(keys) > 1 and not a.all:
        raise Ambiguous(f'several fields match "{a.name}" (--all prints every one):\n' + '\n'.join('  ' + k for k in keys))
    if a.json:
        return {k: F[k] for k in keys}
    lines = []
    for k in keys:
        e = F[k]
        lines.append(f"{k}  ({'configuration: only the constructor writes it' if e['kind'] == 'cfg' else 'member state'})")
        lines += wrap('  ', e['doc'] or '(no comment at the declaration)')
        for p in e.get('parameters', []):
            lines.append(f"  parameter {p['name']} = {p['value']}")
        for label, fs in (('written by', e['writers']), ('read by', e['readers'])):
            lines.append(f'  {label}:' + ('' if fs else ' nothing scanned'))
            lines += ['    ' + ref(d, f) for f in fs]
    return lines


def cmd_route(d, a):
    src, dst = find_key(d['nodes'], a.src, 'node'), find_key(d['nodes'], a.dst, 'node')
    if not src or not dst:
        return None
    # edges: node -> node over a topic, in the setup
    edges = {}
    for t, T in d['topics'].items():
        for p in T['publishers']:
            if not on(p['setups'], a.setup):
                continue
            for s in T['subscribers']:
                if on(s['setups'], a.setup) and s['by'] != p['by']:
                    edges.setdefault(p['by'], []).append((s['by'], t))
    prev, q = {src: None}, deque([src])
    while q:
        u = q.popleft()
        if u == dst:
            break
        for v, t in edges.get(u, []):
            if v not in prev:
                prev[v] = (u, t)
                q.append(v)
    if dst not in prev:
        return [f'no topic chain from {src} to {dst}' + (f' in the {a.setup} setup' if a.setup else '')]
    chain, v = [], dst
    while prev[v]:
        u, t = prev[v]
        chain.insert(0, (u, t, v))
        v = u
    if a.json:
        return [{'from': u, 'topic': t, 'to': v} for u, t, v in chain]
    return [f'{u}  --{t}-->  {v}' for u, t, v in chain]


def cmd_search(d, a):
    q = a.text.lower()
    hits = []
    for n, N in d['nodes'].items():
        if q in n.lower() or q in N['role'].lower():
            hits.append(('node', n, N['role']))
        for p in N['parameters']:
            if q in p['name'].lower() or q in (p.get('note') or '').lower():
                hits.append(('param', f"{n}: {p['name']}", f"default {p['default']}"))
    for t, T in d['topics'].items():
        if q in t.lower() or q in T['description'].lower():
            hits.append(('topic', t, T['description']))
    for fid, f in d['functions'].items():
        if q in f['name'].lower() or q in f.get('summary', '').lower() or q in f.get('details', '').lower():
            hits.append(('fn', f"{f['name']}  {f['file']}:{f['lines'][0]}", f.get('summary', '')))
    for k, e in d['fields'].items():
        if q in k.lower() or q in e['doc'].lower():
            hits.append(('field', k, e['doc']))
    if not hits:
        return None
    if a.json:
        return [{'kind': k, 'name': n, 'text': t} for k, n, t in hits]
    return [f'{k:6s} {n}' + (f'  - {t[:110]}' if t else '') for k, n, t in hits[:a.limit]] + (
        [f'... {len(hits) - a.limit} more (--limit N)'] if len(hits) > a.limit else [])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0], formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog='\n'.join(__doc__.split('\n')[2:]))
    ap.add_argument('--json', action='store_true', help='print JSON instead of text')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('status')
    for c in ('node', 'topic'):
        p = sub.add_parser(c)
        p.add_argument('name')
        p.add_argument('--setup', choices=SETUPS)
    sub.add_parser('fn').add_argument('name')
    for c in ('callers', 'callees'):
        p = sub.add_parser(c)
        p.add_argument('name')
        p.add_argument('--depth', type=int, default=1)
    p = sub.add_parser('param')
    p.add_argument('name')
    p.add_argument('--node')
    p.add_argument('--setup', choices=SETUPS)
    p = sub.add_parser('field')
    p.add_argument('name')
    p.add_argument('--all', action='store_true')
    p = sub.add_parser('route')
    p.add_argument('src')
    p.add_argument('dst')
    p.add_argument('--setup', choices=SETUPS)
    p = sub.add_parser('search')
    p.add_argument('text')
    p.add_argument('--limit', type=int, default=40)
    # allow --json after the command too
    argv = sys.argv[1:]
    want_json = '--json' in argv
    a = ap.parse_args([x for x in argv if x != '--json'])
    a.json = want_json

    d = load()
    if a.cmd != 'status':
        warn_stale(d)
    fn = {'status': cmd_status, 'node': cmd_node, 'topic': cmd_topic, 'fn': cmd_fn, 'param': cmd_param, 'field': cmd_field,
          'route': cmd_route, 'search': cmd_search,
          'callers': lambda d, a: cmd_calls(d, a, 'callers'), 'callees': lambda d, a: cmd_calls(d, a, 'calls')}[a.cmd]
    try:
        out = fn(d, a)
    except Ambiguous as e:
        print(e)
        sys.exit(2)
    if out is None:
        print(f'nothing matches "{getattr(a, "name", None) or getattr(a, "text", None) or (a.src + " / " + a.dst)}"; try: kb_query.py search TEXT')
        sys.exit(1)
    if a.json:
        print(json.dumps(out, indent=1, ensure_ascii=False))
    else:
        print('\n'.join(out))
    if a.cmd == 'status' and out and stale(d):
        sys.exit(4)


if __name__ == '__main__':
    main()
