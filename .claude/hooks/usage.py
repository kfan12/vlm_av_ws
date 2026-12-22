#!/usr/bin/env python3
"""Token usage of Claude Code sessions in this repository, per task.

  python3 usage.py statusline         the status line (settings.json "statusLine"): reads the
                                      status line JSON on stdin, prints one line with the context
                                      size, the current task's tokens, the session's tokens and
                                      cost, the plan's 5-hour and 7-day usage and whether the
                                      prompt cache is still warm (minutes left)
  python3 usage.py record             from the Stop hook (hook.py stop-check): writes every task
                                      of the session to .git/claude_usage/sessions/<sid>.json
  python3 usage.py report [--last N] [--session SID] [--days D]
                                      one row per task, newest last, from the live transcripts
                                      and the recorded sessions (a transcript Claude Code has
                                      cleaned up survives in the record)

A task is one prompt typed by the user and every API call up to the next one; a slash command
that Claude Code answers by itself (/context, /cost) starts no task. Subagent calls count to
the task during which they ran (by timestamp) and are shown apart.

The numbers come from the transcripts (~/.claude/projects/<project>/<sid>.jsonl): each API
response repeats its usage on every content block, so calls are counted once per message id.
"in" is every input token the model read (uncached + cache write + cache read); "ctx" is the
input of the latest call, the size of the context. The status line also keeps the last JSON
it received in .git/claude_usage/statusline_input.json, for debugging the line.
"""
import argparse
import glob
import json
import os
import re
import sys
import time
from datetime import datetime, timezone

WS = os.environ.get('VLM_AV_WS', os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
FIELDS = ('input_tokens', 'cache_creation_input_tokens', 'cache_read_input_tokens', 'output_tokens')
# a user entry with this start is Claude Code's own record of a local command, not a prompt
NOT_PROMPT = ('<local-command-stdout>', '<local-command-caveat>', '<local-command-stderr>')


def store():
    d = os.path.join(WS, '.git', 'claude_usage')
    os.makedirs(os.path.join(d, 'sessions'), exist_ok=True)
    return d


def projects_dir():
    base = os.environ.get('CLAUDE_CONFIG_DIR') or os.path.expanduser('~/.claude')
    return os.path.join(base, 'projects', re.sub(r'[^A-Za-z0-9]', '-', os.path.realpath(WS)))


def parse_ts(s):
    try:
        return datetime.fromisoformat(s.replace('Z', '+00:00')).timestamp()
    except (AttributeError, ValueError):
        return 0.0


def prompt_text(entry):
    """The prompt text of a user entry, or None when the entry is no prompt (a tool result, a
    meta message, a local command's output)."""
    if entry.get('isMeta') or entry.get('isSidechain'):
        return None
    content = (entry.get('message') or {}).get('content')
    if isinstance(content, list):
        if any(isinstance(b, dict) and b.get('type') == 'tool_result' for b in content):
            return None
        content = ' '.join(b.get('text', '') for b in content if isinstance(b, dict) and b.get('type') == 'text')
    if not isinstance(content, str) or not content.strip() or content.startswith(NOT_PROMPT):
        return None
    return content


def calls(path):
    """(timestamp, usage) per API call of one transcript, once per message id, in order."""
    seen = {}
    try:
        f = open(path, encoding='utf-8', errors='replace')
    except OSError:
        return []
    with f:
        for line in f:
            if '"usage"' not in line:
                continue
            try:
                e = json.loads(line)
            except ValueError:
                continue    # a line still being written
            msg = e.get('message') or {}
            u = msg.get('usage')
            if e.get('type') != 'assistant' or not isinstance(u, dict):
                continue
            seen[msg.get('id') or e.get('uuid')] = (parse_ts(e.get('timestamp')), {k: u.get(k) or 0 for k in FIELDS})
    return list(seen.values())


def empty():
    return {'calls': 0, **{k: 0 for k in FIELDS}}


def add(tot, u):
    tot['calls'] += 1
    for k in FIELDS:
        tot[k] += u[k]


def tasks(transcript):
    """The tasks of one session: prompt, start time, main-agent totals, subagent totals, and the
    context size of the last main call."""
    out, cur = [], None
    pending_cmd = None   # a slash command becomes a task only once an API call follows it
    seen = set()
    try:
        f = open(transcript, encoding='utf-8', errors='replace')
    except OSError:
        return []
    with f:
        for line in f:
            try:
                e = json.loads(line)
            except ValueError:
                continue
            t = e.get('type')
            if t == 'user':
                text = prompt_text(e)
                if text is None:
                    continue
                task = {'id': e.get('uuid'), 'start': parse_ts(e.get('timestamp')), 'prompt': text[:200],
                        'main': empty(), 'sub': empty(), 'ctx': 0}
                if text.startswith('<command-name>'):
                    pending_cmd = task
                else:
                    pending_cmd = None
                    cur = task
                    out.append(cur)
            elif t == 'assistant' and not e.get('isSidechain'):
                msg = e.get('message') or {}
                u = msg.get('usage')
                key = msg.get('id') or e.get('uuid')
                if not isinstance(u, dict) or key in seen:
                    continue
                seen.add(key)
                if pending_cmd is not None:
                    cur, pending_cmd = pending_cmd, None
                    out.append(cur)
                if cur is None:
                    cur = {'id': None, 'start': parse_ts(e.get('timestamp')), 'prompt': '', 'main': empty(), 'sub': empty(), 'ctx': 0}
                    out.append(cur)
                usage = {k: u.get(k) or 0 for k in FIELDS}
                add(cur['main'], usage)
                cur['ctx'] = usage['input_tokens'] + usage['cache_creation_input_tokens'] + usage['cache_read_input_tokens']
    sub_dir = os.path.join(os.path.dirname(transcript), os.path.basename(transcript)[:-len('.jsonl')], 'subagents')
    starts = [t['start'] for t in out]
    for p in glob.glob(os.path.join(sub_dir, '**', '*.jsonl'), recursive=True):
        for ts, usage in calls(p):
            i = max((j for j, s in enumerate(starts) if s <= ts), default=None)
            if i is not None:
                add(out[i]['sub'], usage)
    return out


def total_in(t):
    return t['input_tokens'] + t['cache_creation_input_tokens'] + t['cache_read_input_tokens']


def k(n):
    if n >= 1e6:
        return f'{n / 1e6:.1f}M'
    if n >= 1e3:
        return f'{n / 1e3:.0f}k' if n >= 1e4 else f'{n / 1e3:.1f}k'
    return str(n)


def cached_pct(t):
    n = total_in(t)
    return f'{100 * t["cache_read_input_tokens"] / n:.0f}%' if n else '-'


def statusline(data):
    try:
        with open(os.path.join(store(), 'statusline_input.json'), 'w') as f:
            json.dump(data, f, indent=1)
    except OSError:
        pass
    path = data.get('transcript_path') or ''
    ts = tasks(path) if path.endswith('.jsonl') else []
    parts = []
    model = (data.get('model') or {}).get('display_name')
    if model:
        parts.append(model)
    if ts:
        cur = ts[-1]
        ctx = next((t['ctx'] for t in reversed(ts) if t['ctx']), 0)
        # Claude Code's own percentage is against the window this session may use, which can be
        # smaller than the model's maximum that context_window_size reports
        pct = (data.get('context_window') or {}).get('used_percentage')
        parts.append(f'ctx {k(ctx)}' + (f' ({pct:.0f}% used)' if isinstance(pct, (int, float)) else ''))
        m, s = cur['main'], cur['sub']
        line = f'task {m["calls"]} calls, in {k(total_in(m))} ({cached_pct(m)} cached), out {k(m["output_tokens"])}'
        if s['calls']:
            line += f', agents {s["calls"]} calls {k(total_in(s) + s["output_tokens"])}'
        parts.append(line)
        sess = empty()
        for t in ts:
            for part in (t['main'], t['sub']):
                sess['calls'] += part['calls']
                for f_ in FIELDS:
                    sess[f_] += part[f_]
        parts.append(f'session {len(ts)} tasks, in {k(total_in(sess))}, out {k(sess["output_tokens"])}')
    cost = (data.get('cost') or {}).get('total_cost_usd')
    if cost is not None:
        parts.append(f'${cost:.2f}')
    limits = []
    for key, name in (('five_hour', '5h'), ('seven_day', '7d')):
        lim = (data.get('rate_limits') or {}).get(key) or {}
        if isinstance(lim.get('used_percentage'), (int, float)):
            txt = f'{name} {lim["used_percentage"]:.0f}%'
            if key == 'five_hour' and lim.get('resets_at'):
                txt += ' (resets ' + time.strftime('%H:%M', time.localtime(lim['resets_at'])) + ')'
            limits.append(txt)
    if limits:
        parts.append('plan ' + ', '.join(limits))
    cache = data.get('prompt_cache') or {}
    if 'warm' in cache:
        left = (cache.get('expires_at') or 0) - time.time()
        parts.append(f'cache warm {left / 60:.0f}m' if cache['warm'] and left > 0 else 'cache cold')
    print(' | '.join(parts))


def record(data):
    sid = data.get('session_id')
    path = data.get('transcript_path') or ''
    if not sid or not path.endswith('.jsonl'):
        return
    ts = tasks(path)
    if not ts:
        return
    out = os.path.join(store(), 'sessions', f'{sid}.json')
    tmp = out + '.tmp'
    with open(tmp, 'w') as f:
        json.dump({'session': sid, 'transcript': path, 'recorded': time.time(), 'tasks': ts}, f)
    os.replace(tmp, out)


def report(argv):
    ap = argparse.ArgumentParser(prog='usage.py report', description='Token usage per task, newest last.')
    ap.add_argument('--last', type=int, default=20, help='rows to show (default 20, 0 for all)')
    ap.add_argument('--session', help='only this session (an id prefix)')
    ap.add_argument('--days', type=float, help='only tasks started in the last D days')
    a = ap.parse_args(argv)
    sessions = {}
    for p in glob.glob(os.path.join(store(), 'sessions', '*.json')):
        try:
            with open(p) as f:
                d = json.load(f)
            sessions[d['session']] = d['tasks']
        except (OSError, ValueError, KeyError):
            continue
    for p in glob.glob(os.path.join(projects_dir(), '*.jsonl')):
        sessions[os.path.basename(p)[:-len('.jsonl')]] = tasks(p)   # the live transcript wins
    rows = []
    since = time.time() - a.days * 86400 if a.days else 0
    for sid, ts in sessions.items():
        if a.session and not sid.startswith(a.session):
            continue
        rows += [(sid, t) for t in ts if t['start'] >= since and (t['main']['calls'] or t['sub']['calls'])]
    rows.sort(key=lambda r: r[1]['start'])
    if a.last:
        rows = rows[-a.last:]
    hdr = f'{"started":16} {"session":8} {"calls":>5} {"in":>7} {"cached":>6} {"out":>6} {"agents":>7}  prompt'
    print(hdr)
    print('-' * len(hdr))
    tot = empty()
    for sid, t in rows:
        m, s = t['main'], t['sub']
        for part in (m, s):
            tot['calls'] += part['calls']
            for f_ in FIELDS:
                tot[f_] += part[f_]
        when = datetime.fromtimestamp(t['start'], timezone.utc).astimezone().strftime('%Y-%m-%d %H:%M')
        prompt = ' '.join(t['prompt'].split())[:60]
        agents = k(total_in(s) + s['output_tokens']) if s['calls'] else '-'
        print(f'{when:16} {sid[:8]:8} {m["calls"]:>5} {k(total_in(m)):>7} {cached_pct(m):>6} {k(m["output_tokens"]):>6} {agents:>7}  {prompt}')
    print('-' * len(hdr))
    print(f'{len(rows)} tasks: {tot["calls"]} calls, in {k(total_in(tot))} ({cached_pct(tot)} cached), out {k(tot["output_tokens"])}')


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    if cmd == 'report':
        return report(sys.argv[2:])
    if cmd not in ('statusline', 'record'):
        sys.exit(__doc__)
    try:
        data = json.load(sys.stdin)
    except ValueError:
        data = {}
    (statusline if cmd == 'statusline' else record)(data)


if __name__ == '__main__':
    main()
