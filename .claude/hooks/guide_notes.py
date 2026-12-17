#!/usr/bin/env python3
"""Notes on the source guide: questions, comments and change requests anchored to model blocks,
wires, ports or source lines, kept private in <git dir>/source_guide_notes/ (never committed).

Three kinds of thread (tools/vscode_source_guide shows them in the panel):
  ask      answered by a separate read-only Claude run that the extension starts (ask_prompt)
  modify   a request file Claude in the terminal is pointed at; Claude answers with `reply`
  comment  kept for later; listed to Claude once, at the prompt after it was written

Claude's commands:
  python3 .claude/hooks/guide_notes.py reply ID "what was done or found"
  python3 .claude/hooks/guide_notes.py list [--open]
  python3 .claude/hooks/guide_notes.py show ID
The extension's commands take JSON on stdin and print JSON: add, say, mark, status, delete,
threads, ask-prompt, request. The hooks call prompt_news() and stop_news().

Each thread carries marks with their times: sent, seen (the request reached Claude), working
(files changed while it was being done), done (Claude replied), failed.
"""
import fcntl
import json
import os
import subprocess
import sys
import time

MAX_EXCERPT = 80        # source lines quoted per anchored block in a prompt
MAX_THREADS = 500


def ws_default():
    return os.environ.get('VLM_AV_WS', os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))


def store_dir(ws):
    r = subprocess.run(['git', 'rev-parse', '--absolute-git-dir'], cwd=ws, capture_output=True, text=True)
    g = r.stdout.strip()
    if r.returncode != 0 or not g:
        return None
    d = os.path.join(g, 'source_guide_notes')
    os.makedirs(os.path.join(d, 'requests'), exist_ok=True)
    return d


class Store:
    """threads.json under an exclusive lock: the extension, the hooks and Claude all write it."""

    def __init__(self, ws):
        self.ws = ws
        self.dir = store_dir(ws)
        if not self.dir:
            raise RuntimeError('not a git repository')
        self.path = os.path.join(self.dir, 'threads.json')

    def __enter__(self):
        self.lock = open(os.path.join(self.dir, 'lock'), 'w')
        fcntl.flock(self.lock, fcntl.LOCK_EX)
        try:
            with open(self.path) as f:
                self.data = json.load(f)
        except (OSError, ValueError):
            self.data = {'next': 1, 'threads': [], 'seen': {}}
        self.data.setdefault('seen', {})
        self.dirty = False
        return self

    def __exit__(self, *exc):
        if self.dirty and exc[0] is None:
            self.data['threads'] = self.data['threads'][-MAX_THREADS:]
            self.data['written'] = time.time()
            tmp = self.path + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(self.data, f, indent=1)
            os.replace(tmp, self.path)
        fcntl.flock(self.lock, fcntl.LOCK_UN)
        self.lock.close()

    def get(self, tid):
        for t in self.data['threads']:
            if t['id'] == int(tid):
                return t
        raise KeyError(f'no thread {tid}')

    def changed(self):
        self.dirty = True


def _mark(t, what):
    t.setdefault('marks', {})[what] = time.time()


# ---------------------------------------------------------------- anchors as text

def _anchor_lines(a):
    k = a.get('t')
    if k == 'block':
        where = f" ({a['f']} L{a['l']}-{a.get('e') or a['l']})" if a.get('f') else ''
        return f"block {a.get('kind', '')} `{a.get('name', a.get('id'))}`{where}".replace('  ', ' ')
    if k == 'wire':
        sig = ', '.join(a.get('signals', [])[:12])
        return f"wire `{a.get('from')}` -> `{a.get('to')}` ({a.get('kind')}: {sig}) in level `{a.get('level')}`"
    if k == 'port':
        return f"{a.get('side', '')} port `{a.get('name')}` ({a.get('kind')}) of `{a.get('block') or a.get('level')}`".replace('  ', ' ')
    if k == 'lines':
        return f"lines {a['f']} L{a['a']}-{a['b']}"
    return json.dumps(a)


def anchor_text(anchor):
    items = anchor.get('items', [])
    out = [f'- {_anchor_lines(a)}' for a in items]
    if anchor.get('path'):
        setup = f" (setup filter: {anchor['setup']})" if anchor.get('setup') not in (None, 'all') else ''
        out.append(f"- seen in the model at: {' > '.join(anchor['path'])}{setup}")
    return '\n'.join(out)


def _excerpts(ws, anchor):
    """The current source of every anchored block and line range, numbered."""
    out = []
    for a in anchor.get('items', []):
        f = a.get('f')
        if not f or f.startswith('/') or '..' in f.split('/'):
            continue
        lo, hi = (a.get('a'), a.get('b')) if a.get('t') == 'lines' else (a.get('l'), a.get('e') or a.get('l'))
        if not lo:
            continue
        try:
            with open(os.path.join(ws, f), encoding='utf-8', errors='replace') as fh:
                lines = fh.read().splitlines()
        except OSError:
            continue
        hi = min(hi, len(lines), lo + MAX_EXCERPT - 1)
        body = '\n'.join(f'{n:5d}  {lines[n - 1]}' for n in range(lo, hi + 1))
        out.append(f'{f} L{lo}-{hi}:\n```\n{body}\n```')
    return '\n\n'.join(out)


def _history(t):
    return '\n\n'.join(f"**{'User' if m['who'] == 'user' else 'Claude'}:** {m['text']}" for m in t['msgs'][:-1])


def ask_prompt(ws, t):
    hist = _history(t)
    return f"""You answer a question asked in the vlm_av_ws source guide (a block-diagram map of this repository's code)
about what the user selected there.
This run is read-only: you have Read, Grep, Glob and `python3 tools/avkit/kb_query.py`
(node, fn, callers, callees, topic, param, field, route, search; `--help` lists them).
Answer the question directly, cite `file:line` for every claim about the code, and keep it short: a few paragraphs or a list, Markdown.
If the answer needs a change to the code, say what you would change; the user can turn it into a change request.

Selection:
{anchor_text(t['anchor'])}

{_excerpts(ws, t['anchor'])}
{('Earlier in this thread:' + chr(10) + hist + chr(10)) if hist else ''}
Question: {t['msgs'][-1]['text']}
"""


def write_request(ws, t):
    """The file Claude in the terminal is pointed at; returns its repo-relative path."""
    d = store_dir(ws)
    path = os.path.join(d, 'requests', f"{t['id']}.md")
    hist = _history(t)
    text = f"""# Source guide request {t['id']}

The user selected this in the source guide (the VS Code panel) and asks for a change.

## Selection

{anchor_text(t['anchor'])}

{_excerpts(ws, t['anchor'])}
{('## Earlier in this thread' + chr(10) + chr(10) + hist + chr(10)) if hist else ''}
## Request

{t['msgs'][-1]['text']}

## How to do it

Work as for any request: the per-directory CLAUDE.md of what you touch, the protected paths, a build after a C++ change.
If the request is unclear or conflicts with a project rule, ask in the terminal instead of guessing.
When done (or if you decided not to change anything), answer the thread so the panel shows it:

    python3 .claude/hooks/guide_notes.py reply {t['id']} "one or two sentences: what changed, or why nothing did"

Your changes appear on the same blocks in the panel, where the user approves or reverts them.
"""
    with open(path, 'w') as f:
        f.write(text)
    return os.path.relpath(path, ws)


# ---------------------------------------------------------------- hook entries

def prompt_news(ws, sid, prompt):
    """UserPromptSubmit: a prompt that names a request file marks the request seen and active for
    this session; comments written since the last prompt are listed once."""
    lines = []
    with Store(ws) as s:
        for t in s.data['threads']:
            named = t['kind'] == 'modify' and t.get('request') and t['request'] in (prompt or '')
            if named and 'seen' not in t.get('marks', {}):
                _mark(t, 'seen')
                t['sid'] = sid
                s.changed()
        last = s.data['seen'].get(sid)
        if last is None:
            s.data['seen'][sid] = time.time()
            s.changed()
            return lines
        new = [t for t in s.data['threads'] if t['kind'] == 'comment' and t['status'] == 'open' and t['created'] > last]
        if new:
            lines.append('the user left comments in the source guide (for context; act on them only when asked):')
            for t in new[-10:]:
                on = _anchor_lines(t['anchor']['items'][0]) if t['anchor'].get('items') else 'the guide'
                lines.append(f"  #{t['id']} on {on}: {t['msgs'][0]['text'][:300]}")
        s.data['seen'][sid] = time.time()
        s.changed()
    return lines


def stop_news(ws, sid, changed_files):
    """Stop: a request being done in this session gets the working mark when files changed; one
    that is still unanswered is named so Claude replies (once per request and stop)."""
    open_ = []
    with Store(ws) as s:
        for t in s.data['threads']:
            if t['kind'] != 'modify' or t.get('sid') != sid or 'done' in t.get('marks', {}):
                continue
            if changed_files and 'working' not in t.get('marks', {}):
                _mark(t, 'working')
                t['files'] = sorted(changed_files)[:20]
                s.changed()
            if not t.get('reminded'):
                t['reminded'] = True
                s.changed()
                open_.append(t['id'])
    return open_


# ---------------------------------------------------------------- command line

def _threads_out(s):
    return {'threads': s.data['threads'], 'written': s.data.get('written', 0)}


def cmd_json(ws, cmd, req):
    with Store(ws) as s:
        if cmd == 'threads':
            return _threads_out(s)
        if cmd == 'add':
            kind = req.get('kind')
            if kind not in ('ask', 'modify', 'comment') or not (req.get('text') or '').strip():
                return {'error': 'a thread needs a kind (ask, modify, comment) and text'}
            t = {'id': s.data['next'], 'kind': kind, 'anchor': req.get('anchor') or {}, 'status': 'open',
                 'created': time.time(), 'msgs': [{'who': 'user', 'text': req['text'].strip(), 't': time.time()}], 'marks': {}}
            s.data['next'] += 1
            _mark(t, 'sent')
            s.data['threads'].append(t)
            s.changed()
            return {'thread': t, **_threads_out(s)}
        t = s.get(req['id'])
        if cmd == 'say':
            if req.get('kind') in ('ask', 'modify', 'comment'):
                t['kind'] = req['kind']        # a comment can become a question or a request
            t['msgs'].append({'who': 'user', 'text': req['text'].strip(), 't': time.time()})
            for m in ('seen', 'working', 'done', 'failed'):
                t.get('marks', {}).pop(m, None)
            t.pop('reminded', None)
            _mark(t, 'sent')
            t['status'] = 'open'
        elif cmd == 'mark':
            _mark(t, req['mark'])
            if req.get('error'):
                t['error'] = req['error']
        elif cmd == 'reply':
            t['msgs'].append({'who': 'claude', 'text': req['text'].strip(), 't': time.time()})
            t.pop('error', None)
            t['marks'].pop('failed', None)
            _mark(t, 'done')
        elif cmd == 'status':
            t['status'] = 'resolved' if req.get('status') == 'resolved' else 'open'
        elif cmd == 'delete':
            s.data['threads'] = [x for x in s.data['threads'] if x['id'] != t['id']]
        elif cmd == 'ask-prompt':
            return {'prompt': ask_prompt(ws, t)}
        elif cmd == 'request':
            t['request'] = write_request(ws, t)
            s.changed()
            return {'request': t['request'], 'line': f"Do the source-guide request in {t['request']}"}
        else:
            return {'error': f'unknown command {cmd!r}'}
        s.changed()
        return _threads_out(s)


def main(argv):
    ws = ws_default()
    cmd = argv[1] if len(argv) > 1 else ''
    try:
        if cmd == 'reply' and len(argv) >= 4:              # Claude, from the terminal
            cmd_json(ws, 'reply', {'id': argv[2], 'text': ' '.join(argv[3:])})
            print(f'replied to source-guide thread {argv[2]}')
            return 0
        if cmd in ('list', 'show'):
            with Store(ws) as s:
                ts = s.data['threads']
                if cmd == 'show':
                    ts = [s.get(argv[2])]
                elif '--open' in argv:
                    ts = [t for t in ts if t['status'] == 'open']
                for t in ts:
                    marks = ','.join(m for m in ('sent', 'seen', 'working', 'done', 'failed') if m in t.get('marks', {}))
                    print(f"#{t['id']} {t['kind']} [{t['status']}; {marks}]")
                    print('  ' + anchor_text(t['anchor']).replace('\n', '\n  '))
                    for m in t['msgs'] if cmd == 'show' else t['msgs'][:1]:
                        print(f"  {m['who']}: {m['text'][:2000 if cmd == 'show' else 200]}")
            return 0
        req = json.loads(sys.stdin.read() or '{}')
        print(json.dumps(cmd_json(ws, cmd, req)))
        return 0
    except (KeyError, ValueError, RuntimeError) as e:
        print(json.dumps({'error': str(e).strip("'")}))
        return 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
