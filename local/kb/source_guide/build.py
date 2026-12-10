"""build.py - merge the extracted functions and their comments, the node write-ups and the function
blocks from flow.py, and write the source guide page (local/kb/source_guide.html and a
publishable copy)."""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, HERE)
import descriptions as K  # noqa: E402  (after the path setup above)

src = json.load(open(os.path.join(HERE, 'extracted.json')))
EM = chr(0x2014)

# nodes in GROUPS order (the ones it does not name last, by name), not in the order extract.py found them: the page's
# search lists hits in this order and links a shared header to the first node that includes it
_rank = {n: i for i, n in enumerate(n for _, names in K.GROUPS for n in names)}
src['nodes'] = dict(sorted(src['nodes'].items(), key=lambda kv: (_rank.get(kv[0], len(_rank)), kv[0])))


def clean(t, n=420):
    t = (t or '').replace(EM, ' - ').replace('–', '-')
    t = re.sub(r'\s+', ' ', t).strip()
    return t if len(t) <= n else t[:n].rsplit(' ', 1)[0] + ' ...'


files = {}
users = {}
for node, r in src['nodes'].items():
    for f in r['files']:
        users.setdefault(f, []).append(node)

missing_desc = []
for f, v in src['files'].items():
    base = os.path.basename(f)
    items = []
    for it in v['items']:
        doc = clean(it['doc'])
        if not doc and it['kind'] == 'fn':
            missing_desc.append(f'{f}:{it["line"]} {it["name"]}')
        rec = {'k': it['kind'], 'n': it['name'], 'l': it['line'], 'e': it.get('end', it['line']),
               's': clean(it['sig'], 300), 'd': doc}
        # the rest of the comment: further paragraphs, and the @param / @return (Args / Returns) notes
        if it.get('more'):
            rec['x'] = clean(it['more'], 1600)
        if it.get('params'):
            rec['pa'] = {k: clean(t, 300) for k, t in it['params'].items()}
        if it.get('ret'):
            rec['r'] = clean(it['ret'], 300)
        items.append(rec)
    role = K.FILE_ROLE.get(base) or clean(v['header'], 520)
    files[f] = {'loc': v['loc'], 'role': role, 'users': users.get(f, []), 'items': items}

nodes = {}
unresolved = []
no_meta = []
for node, r in src['nodes'].items():
    meta = K.NODES.get(node)
    if meta is None:
        no_meta.append(node)
        meta = {'role': 'No description yet (add it to local/kb/source_guide/descriptions.py NODES).',
                'setups': '-', 'trigger': '-', 'flow': []}
    flow = []
    for fn, text in meta['flow']:
        hit = None
        for f in r['files']:
            for it in files[f]['items']:
                if it['n'] == fn or it['n'].endswith('::' + fn) or it['n'].endswith('.' + fn):
                    hit = (f, it['l'], it['n'])
                    break
            if hit:
                break
        if not hit:
            unresolved.append(f'{node}: {fn}')
        flow.append({'fn': fn, 't': text, 'f': hit[0] if hit else None, 'l': hit[1] if hit else None})
    nodes[node] = {'pkg': r['package'], 'files': r['files'], 'role': meta['role'], 'setups': meta['setups'],
                   'trigger': meta['trigger'], 'flow': flow}

import flow  # noqa: E402  (after the tables above: it reads the per-file items)
blocks, flow_problems = flow.build(src, files)

# the comment's parameter and return notes go onto the block's pins (a pin is i:p:<name> or
# o:p:<name> for a parameter, o:r for the return value)
for fid, b in blocks.items():
    it = next((i for i in files.get(b['f'], {}).get('items', []) if i['k'] == 'fn' and i['l'] == b['l']), None)
    if not it:
        continue
    for p in b['pins']:
        note = it.get('r') if p['id'] == 'o:r' else (it.get('pa', {}).get(p['id'][4:]) if p['id'][:4] in ('i:p:', 'o:p:') else None)
        if note:
            p['doc'] = note

# calibration values: per node, every declared parameter with its value per setup (code default,
# parameter YAML, launch override), the blocks that read it, and the cfg pins it fills
import params as P  # noqa: E402
par, par_problems = P.collect(src['nodes'])
for node, pr in par.items():
    own = set(src['nodes'][node]['files'])
    for row in pr['params']:
        rb = []
        for fid, b in blocks.items():
            if b['f'] not in own or node not in b['nodes']:
                continue
            if b['l'] <= row['l'] <= b.get('e', b['l']) and b['f'] == row['f']:
                rb.insert(0, fid)              # the function that declares it
            elif row['field'] and any(p['id'] == f"i:s:{row['field']}" for p in b['pins']):
                rb.append(fid)
                pin = next(p for p in b['pins'] if p['id'] == f"i:s:{row['field']}")
                vals = list(dict.fromkeys(v[0] for v in row['v'].values())) or [row['def']]
                pv = pin.setdefault('pv', [])
                if row['n'] not in [x[0] for x in pv]:
                    pv.append([row['n'], ' / '.join(vals)])
        row['rb'] = list(dict.fromkeys(rb))
    nodes[node]['params'] = pr

# GROUPS, plus every node it does not name placed by folder, then by topics (groups.py)
import groups as Gr  # noqa: E402
import yaml  # noqa: E402
groups, placed = Gr.place(list(nodes), {n: r['package'] for n, r in src['nodes'].items()}, K.GROUPS,
                          yaml.safe_load(open(os.path.join(WS, 'local', 'kb', 'index.yaml')))['nodes'])

# the layered model (system, groups, nodes, functions) for the page's model view
import hier  # noqa: E402
model, model_problems, topic_dir = hier.build(blocks, src['nodes'], groups,
                                              {n: (nodes[n].get('params') or {}).get('setups', []) for n in nodes})

# the hover cards: per topic its message type and the line from descriptions.py TOPICS (who publishes
# and subscribes comes from hier.py); per class field the comment at its declaration in the code
sys.path.insert(0, os.path.join(WS, 'local', 'kb', 'architecture'))
import layout as Lo  # noqa: E402
ttype = {}
for nd in yaml.safe_load(open(os.path.join(WS, 'local', 'kb', 'index.yaml')))['nodes'].values():
    for x in (nd.get('publishes') or []) + (nd.get('subscribes') or []):
        t, _, ty = x.partition(' ')
        if t.startswith('/') and ty:
            ttype.setdefault(t, ty if '/' in ty else ttype.get(t, ty))
for ext in Lo.EXTERNAL.values():
    for path, _ in ext.get('bridges', []):
        for br in yaml.safe_load(open(os.path.join(WS, path))):
            ttype.setdefault(br['ros_topic_name'], br['ros_type_name'])
for b in blocks.values():  # topics only a placeholder names in the index: the type at the code's pin
    for p in b['pins']:
        if p['k'] == 'topic' and p.get('t'):
            for t in p.get('topics') or [p['n']]:
                ttype.setdefault(t, p['t'].replace('::msg::', '/'))
for t, row in topic_dir['topics'].items():
    row['ty'] = ttype.get(t, '')
    row['d'] = K.TOPICS.get(t, '')
topic_problems = ([f'topic without a description (descriptions.py TOPICS): {t}' for t in topic_dir['topics'] if t not in K.TOPICS]
                  + [f'TOPICS entry no longer in the code: {t}' for t in K.TOPICS if t not in topic_dir['topics']])


def field_docs():
    """{class: {field: comment}}: the comment on a member field's declaration line, or the comment
    lines right above it (C++ members; Python self.<field> assignments, first one in the file)"""
    out, n_f, n_d = {}, 0, 0
    for b in blocks.values():
        cls = b.get('cls')
        if not cls:
            continue
        for p in b['pins']:
            if p['k'] not in ('state', 'cfg') or p['n'] in out.get(cls, {}):
                continue
            f = p['n']
            py = b['f'].endswith('.py')
            cand = [b['f']] + [x for n in b['nodes'] for x in src['nodes'][n]['files'] if x != b['f'] and x.endswith('.py') == py]
            if py:
                rx = re.compile(r'^\s*self\.' + re.escape(f) + r'\s*(?::[^=]+)?=[^#\n]*(?:#\s*(.*))?$')
                cm = '#'
            else:
                rx = re.compile(r'^\s*(?:static\s+|mutable\s+|const\s+|constexpr\s+)*[A-Za-z_][\w:<>,\s\*&]*?[\s\*&]'
                                + re.escape(f) + r'\s*(?:\{[^;]*\}|=[^;]*)?;\s*(?://+\s*(.*))?$')
                cm = '//'
            doc = None
            for path in dict.fromkeys(cand):
                lines = open(os.path.join(WS, path), encoding='utf-8').read().split('\n')
                for i, line in enumerate(lines):
                    m = rx.match(line)
                    if not m:
                        continue
                    doc = m.group(1)
                    if not doc:  # the comment block right above
                        j, above = i - 1, []
                        while j >= 0 and lines[j].strip().startswith(cm) and not re.match(r'^\s*' + re.escape(cm) + r'\s*[-=]{3,}', lines[j]):
                            above.insert(0, lines[j].strip()[len(cm):].strip())
                            j -= 1
                        doc = ' '.join(above) or None
                    break
                if doc is not None or any(rx.match(x) for x in lines):
                    break
            n_f += 1
            out.setdefault(cls, {})[f] = clean(doc, 300) if doc else ''
            n_d += bool(doc)
    print(f'member fields {n_f}  with a comment at the declaration {n_d}')
    return {c: {f: d for f, d in v.items() if d} for c, v in out.items()}


fields = field_docs()
data = {'groups': groups, 'placed': placed, 'nodes': nodes, 'files': files, 'blocks': blocks, 'model': model, 'topics': topic_dir['topics'],
        'parties': topic_dir['parties'], 'fields': fields, 'built': __import__('datetime').date.today().isoformat()}
n_fn = sum(1 for v in files.values() for i in v['items'] if i['k'] == 'fn')
n_doc = sum(1 for v in files.values() for i in v['items'] if i['k'] == 'fn' and i['d'])
print(f'nodes {len(nodes)}  files {len(files)}  functions {n_fn}  described {n_doc}')
print('unresolved flow refs:', unresolved or 'none')
print('functions without description:', missing_desc or 'none')

tpl = open(os.path.join(HERE, 'template.html'), encoding='utf-8').read()
# every listed file's text, shown under each function block; ASCII-escaped so the code's own
# non-ASCII characters (em dashes in comments) reach the page as JSON escapes, unchanged
data['src'] = '__SRC__'
src_json = json.dumps({f: open(os.path.join(WS, f), encoding='utf-8').read() for f in files}, ensure_ascii=True)
page = tpl.replace('/*__DATA__*/null', json.dumps(data, ensure_ascii=False).replace('"__SRC__"', src_json).replace('</', '<\\/'))
assert EM not in page, 'em dash in page'

if len(sys.argv) > 1:  # optional: also write the bare page for publishing as an artifact
    open(sys.argv[1], 'w', encoding='utf-8', newline='\n').write(page)
head_end = page.index('</style>') + len('</style>')
note = ('<!-- Per node: its source files, every function with its line range, and what it does.\n'
        '     Generated by local/kb/source_guide/build.sh from the code: the function list, the comment above each function,\n'
        '     and node write-ups in descriptions.py.\n'
        '     Line numbers drift as the code changes: regenerate rather than hand-edit. -->\n')
full = ('<!doctype html>\n<html lang="en">\n<head>\n<meta charset="utf-8">\n'
        '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">\n'
        + note + page[:head_end] + '\n<style>body{margin:0}</style>\n</head>\n<body>' + page[head_end:] + '\n</body>\n</html>\n')
open(os.path.join(WS, 'local', 'kb', 'source_guide.html'), 'w', encoding='utf-8', newline='\n').write(full)
print('wrote local/kb/source_guide.html', len(full), 'bytes')

# the same facts as JSON for agents and scripts (tools/avkit/kb_query.py reads it)
import export  # noqa: E402
cfg_files = {f for n in nodes.values() for f in (n.get('params') or {}).get('files', [])}
launch_dir = os.path.join(WS, 'src', 'robot_bringup', 'launch')
launch_files = {os.path.relpath(os.path.join(dp, f), WS) for dp, _, fs in os.walk(launch_dir) for f in fs if f.endswith('.py')}
bridge_files = {path for ext in Lo.EXTERNAL.values() for path, _ in ext.get('bridges', [])}
n_fn, n_t, n_fl = export.write(os.path.join(WS, 'local', 'kb', 'kb_data.json'), WS, nodes=nodes, files=files, blocks=blocks,
                               src_nodes=src['nodes'], topic_dir=topic_dir, fields=fields, remaps=Lo.REMAPS, built=data['built'],
                               extra_sources=cfg_files | launch_files | bridge_files | {
                                   'local/kb/source_guide/descriptions.py', 'local/kb/architecture/layout.py', 'local/kb/index.yaml'})
print(f'wrote local/kb/kb_data.json ({n_fn} functions, {n_t} topics, {n_fl} fields)')
problems = ([f'node without a write-up: {n}' for n in no_meta]
            + [f'node not in descriptions.py GROUPS: {n}, placed in "{g}" ({why})'
               for n, (g, why) in placed.items()] + [f'cycle step no longer resolves: {u}' for u in unresolved]
            + [f'function without a description: {m}' for m in missing_desc] + flow_problems + par_problems + model_problems + topic_problems)
if problems:
    print(f'source guide: {len(problems)} problem(s)')
    print('\n'.join('  ' + p for p in problems))
    sys.exit(1)
