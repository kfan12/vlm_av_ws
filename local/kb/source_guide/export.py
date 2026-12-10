"""export.py - the source guide's data as one JSON file for agents and scripts (local/kb/kb_data.json),
read by tools/avkit/kb_query.py.

The page embeds the same facts for a browser; this file keeps only what a question about the code
needs, keyed so a lookup is one dictionary access:

  nodes      per node: package, role, trigger, setups, files, cycle steps, entry points, topics in
             and out after the launch remaps, and every declared parameter with its value per setup
  functions  per function ("file:line"): name, line range, class, nodes, the comment above it
             (summary, details, parameter and return notes), callers and callees, topics it
             subscribes and publishes itself, member fields it reads and writes
  topics     per topic: message type, the TOPICS line, and per publisher and subscriber (node or
             party outside the scanned code) the setups and the functions that do it
  fields     per class member ("Class::field"): the comment at its declaration, its writers and
             readers, and the ROS parameter that fills it
  sources    sha1 of every file the facts come from, so a reader can tell when the file is stale

Nothing here is hand-written: the descriptions are the ones the page shows (code comments,
descriptions.py), everything else is derived from the scan.
"""
import hashlib
import json
import os
import subprocess

SCHEMA = 1


def _short_cls(cls):
    if not cls:
        return None
    return cls.split(':')[-1].split('@')[-1]


def _sha1(path):
    return hashlib.sha1(open(path, 'rb').read()).hexdigest()[:12]


def write(path, ws, *, nodes, files, blocks, src_nodes, topic_dir, fields, remaps, built, extra_sources):
    """Write the export to path. remaps: layout.py REMAPS rows (node, from, to, setups)."""
    # ---------------------------------------------------------------- functions
    item_of = {}
    for f, v in files.items():
        for it in v['items']:
            if it['k'] == 'fn':
                item_of[f'{f}:{it["l"]}'] = it

    def node_topic(t, ns):
        """debug_tap's '/debug/' is completed with the node's name"""
        return [t + n for n in ns] if t.endswith('/') else [t]

    funcs = {}
    pub_fns, sub_fns = {}, {}  # code topic name -> [(fid, node)]
    for fid, b in blocks.items():
        it = item_of.get(fid) or {}
        owner = it if it else item_of.get(b.get('owner', ''), {})
        rec = {'name': b['n'], 'file': b['f'], 'lines': [b['l'], b.get('e', b['l'])],
               'class': _short_cls(b.get('cls')), 'nodes': b['nodes'],
               'summary': it.get('d') or ('lambda inside ' + blocks[b['owner']]['n'] if b.get('owner') in blocks else '')}
        if it.get('x'):
            rec['details'] = it['x']
        if b.get('owner') and not it:
            rec['owner'] = b['owner']
            rec['summary'] = rec['summary'] or owner.get('d', '')
        args, ret, t_in, t_out, reads, writes, trig = {}, None, [], [], [], [], None
        for p in b['pins']:
            if p['k'] == 'param' and p['side'] == 'in':
                args[p['n']] = {k: v for k, v in (('type', p.get('t')), ('doc', p.get('doc'))) if v}
            elif p['k'] == 'param' and p['side'] == 'out':
                args.setdefault(p['n'], {})['out'] = True
                if p.get('doc'):
                    args[p['n']]['doc'] = p['doc']
            elif p['k'] == 'ret':
                ret = {k: v for k, v in (('type', p.get('t')), ('doc', p.get('doc'))) if v}
            elif p['k'] == 'topic' and p['side'] == 'in':
                for t in p.get('topics') or [p['n']]:
                    if t.startswith('/'):
                        for x in node_topic(t, b['nodes']):
                            t_in.append(x)
                            for n in b['nodes']:
                                sub_fns.setdefault(x, []).append((fid, n))
            elif p['k'] == 'topic' and p['side'] == 'out' and p['n'].startswith('/'):
                for x in node_topic(p['n'], b['nodes']):
                    t_out.append(x)
                    for n in b['nodes']:
                        pub_fns.setdefault(x, []).append((fid, n))
            elif p['k'] in ('state', 'cfg'):
                (reads if p['side'] == 'in' else writes).append(p['n'])
            elif p['k'] == 'trig':
                trig = p.get('note') or 'timer'
        if args:
            rec['args'] = args
        if ret:
            rec['returns'] = ret
        if trig:
            rec['trigger'] = trig
        rec['calls'] = list(dict.fromkeys(c for c, _ in b['calls'] if c in blocks and c != fid))
        rec['callers'] = list(dict.fromkeys(c for c, _ in b['callers'] if c in blocks and c != fid))
        for k, v in (('subscribes', t_in), ('publishes', t_out), ('reads', reads), ('writes', writes)):
            if v:
                rec[k] = sorted(set(v))
        funcs[fid] = rec

    # ---------------------------------------------------------------- topics
    names = topic_dir['parties']
    code_names = {}  # (node, effective topic) -> code names that become it after the remaps
    for n, a, b, _ in remaps:
        a, b = (x if x.startswith('/') else '/' + x for x in (a, b))
        code_names.setdefault((n, b), set()).add(a)

    def fns_for(index, node, topic):
        want = {topic} | code_names.get((node, topic), set())
        return sorted({fid for t in want for fid, n in index.get(t, []) if n == node})

    topics = {}
    for t, row in topic_dir['topics'].items():
        def side(rows, index):
            out = []
            for pid, st in rows:
                e = {'by': names.get(pid, pid), 'setups': st}
                if pid.startswith('n:'):
                    e['functions'] = fns_for(index, pid[2:], t)
                else:
                    e['external'] = True
                out.append(e)
            return out
        topics[t] = {'type': row.get('ty', ''), 'description': row.get('d', ''),
                     'publishers': side(row['pub'], pub_fns), 'subscribers': side(row['sub'], sub_fns)}

    # ---------------------------------------------------------------- fields
    fld = {}
    for fid, b in blocks.items():
        cls = b.get('cls')
        if not cls:
            continue
        for p in b['pins']:
            if p['k'] not in ('state', 'cfg'):
                continue
            key = f'{_short_cls(cls)}::{p["n"]}'
            e = fld.setdefault(key, {'class': _short_cls(cls), 'kind': p['k'], 'doc': fields.get(cls, {}).get(p['n'], ''),
                                     'writers': [], 'readers': []})
            if p['k'] == 'state':
                e['kind'] = 'state'
            (e['readers'] if p['side'] == 'in' else e['writers']).append(fid)
            if p.get('pv') and 'parameters' not in e:
                e['parameters'] = [{'name': n, 'value': v} for n, v in p['pv']]
    for e in fld.values():
        e['writers'] = sorted(set(e['writers']))
        e['readers'] = sorted(set(e['readers']))

    # ---------------------------------------------------------------- nodes
    nd = {}
    for n, r in nodes.items():
        pr = r.get('params') or {}
        params = []
        for row in pr.get('params', []):
            values = {s: {'value': v[0], 'from': v[1], 'overrides_default': bool(v[2])} for s, v in row.get('v', {}).items()}
            params.append({'name': row['n'], 'default': row['def'], 'declared': f"{row['f']}:{row['l']}", 'field': row.get('field'),
                           'note': row.get('note') or '', 'values': values,
                           'readers': row.get('rb', []), **({'sync': row['sync']} if row.get('sync') else {})})
        own = set(src_nodes[n]['files'])
        entry = [fid for fid, f in funcs.items() if f['file'] in own and n in f['nodes'] and not any(n in funcs[c]['nodes'] for c in f['callers'])
                 and (f.get('subscribes') or f.get('trigger') or len(f['nodes']) == 1)]
        nd[n] = {'package': r['pkg'], 'role': r['role'], 'trigger': r['trigger'], 'setups': pr.get('setups', []),
                 'setups_text': r['setups'], 'files': r['files'],
                 'cycle': [{'step': s['fn'], 'function': f"{s['f']}:{s['l']}" if s['f'] else None, 'what': s['t']} for s in r['flow']],
                 'entry_points': sorted(entry, key=lambda f: (funcs[f]['file'], funcs[f]['lines'][0])),
                 'subscribes': sorted(t for t, v in topics.items() if any(e['by'] == n for e in v['subscribers'])),
                 'publishes': sorted(t for t, v in topics.items() if any(e['by'] == n for e in v['publishers'])),
                 'parameters': params}

    # ---------------------------------------------------------------- staleness
    src_files = sorted(set(files) | set(extra_sources))
    sources = {f: _sha1(os.path.join(ws, f)) for f in src_files if os.path.exists(os.path.join(ws, f))}
    try:
        head = subprocess.run(['git', '-C', ws, 'rev-parse', '--short', 'HEAD'], capture_output=True, text=True).stdout.strip()
    except OSError:
        head = ''
    data = {'schema': SCHEMA, 'built': built, 'head': head,
            'generated_by': 'local/kb/source_guide/build.sh (export.py); query with tools/avkit/kb_query.py',
            'setups': ['vlm', 'aeb', 'lidar', 'acc', 'overtake'],
            'nodes': nd, 'functions': funcs, 'topics': topics, 'fields': dict(sorted(fld.items())), 'sources': sources}
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        json.dump(data, fh, ensure_ascii=False, indent=1, sort_keys=False)
        fh.write('\n')
    return len(funcs), len(topics), len(fld)
