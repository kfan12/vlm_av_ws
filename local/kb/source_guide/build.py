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

# nodes in GROUPS order (ungrouped last, by name), not in the order extract.py found them: the page's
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
grouped = {n for _, names in K.GROUPS for n in names}
for node, r in src['nodes'].items():
    meta = K.NODES.get(node)
    if meta is None:
        no_meta.append(node)
        meta = {'role': 'No description yet (add it to local/kb/source_guide/descriptions.py NODES).',
                'setups': '-', 'trigger': '-', 'flow': []}
    if node not in grouped:
        no_meta.append(f'{node} (not in GROUPS)')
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

groups = [(g, [n for n in names if n in nodes]) for g, names in K.GROUPS]

# the layered model (system, groups, nodes, functions) for the page's model view
import hier  # noqa: E402
model, model_problems = hier.build(blocks, src['nodes'], [x for x in groups if x[1]],
                                   {n: (nodes[n].get('params') or {}).get('setups', []) for n in nodes})
extra = sorted(n for n in nodes if n not in grouped)
if extra:
    groups.append(('Not yet grouped', extra))
data = {'groups': groups, 'nodes': nodes, 'files': files, 'blocks': blocks, 'model': model, 'built': __import__('datetime').date.today().isoformat()}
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
problems = ([f'node without a write-up: {n}' for n in no_meta] + [f'cycle step no longer resolves: {u}' for u in unresolved]
            + [f'function without a description: {m}' for m in missing_desc] + flow_problems + par_problems + model_problems)
if problems:
    print(f'source guide: {len(problems)} problem(s)')
    print('\n'.join('  ' + p for p in problems))
    sys.exit(1)
