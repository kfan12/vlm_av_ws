"""docparse.py - split a function's comment into what the source guide shows.

A C++ comment above a function (or a Python comment above a def) reads:

    // Summary paragraph: what the function does, one or more sentences.
    //
    // Further paragraphs: why it is done this way, history, caveats.
    // @param name   what the argument means (unit, frame)
    // @return       what comes back

A Python docstring uses the same summary and paragraphs, with Google-style sections:

    Args:
        name: what the argument means
    Returns:
        what comes back

parse() returns {'doc': summary, 'more': the other paragraphs, 'params': {name: text}, 'ret': text}.
"""
import re

_SEP = re.compile(r'-+\s*[\w ]*-*')          # '------ speed profile' banner lines, not prose
_TAG = re.compile(r'@(param|return|returns)\b\s*(.*)')


def _paragraphs(lines):
    paras, cur = [], []
    for ln in lines:
        if ln.strip():
            cur.append(ln.strip())
        elif cur:
            paras.append(' '.join(cur))
            cur = []
    if cur:
        paras.append(' '.join(cur))
    return paras


def parse(lines, py_doc=False):
    """lines: the comment's text lines with the comment markers removed, blank lines kept."""
    body, params, ret = [], {}, ''
    tag = None          # ('param', name) or ('return',) while continuation lines follow a tag
    section = None      # 'args' / 'returns' inside a docstring
    indent = None
    for raw in lines:
        s = raw.strip()
        if not py_doc and _SEP.fullmatch(s):
            continue
        if py_doc and s in ('Args:', 'Arguments:', 'Parameters:'):
            section, tag = 'args', None
            continue
        if py_doc and s in ('Returns:', 'Return:', 'Yields:'):
            section, tag = 'returns', None
            continue
        if section == 'args':
            if not s:
                tag = None
                continue
            lead = len(raw) - len(raw.lstrip())
            m = re.match(r'(\*{0,2}\w+)(?:\s*\([^)]*\))?:\s*(.*)', s)
            if m and (indent is None or lead <= indent):
                indent = lead
                tag = ('param', m.group(1).lstrip('*'))
                params[tag[1]] = m.group(2)
            elif tag:
                params[tag[1]] = (params[tag[1]] + ' ' + s).strip()
            continue
        if section == 'returns':
            if s:
                ret = (ret + ' ' + s).strip()
            else:
                section = None
            continue
        m = _TAG.match(s)
        if m:
            if m.group(1) == 'param':
                pm = re.match(r'(\w+)\s*:?\s*(.*)', m.group(2))
                if pm:
                    tag = ('param', pm.group(1))
                    params[tag[1]] = pm.group(2)
            else:
                tag = ('return',)
                ret = m.group(2)
            continue
        if tag and s:
            if tag[0] == 'param':
                params[tag[1]] = (params[tag[1]] + ' ' + s).strip()
            else:
                ret = (ret + ' ' + s).strip()
            continue
        tag = None
        body.append(raw)
    paras = _paragraphs(body)
    return {'doc': paras[0] if paras else '', 'more': '\n'.join(paras[1:]), 'params': params, 'ret': ret}
