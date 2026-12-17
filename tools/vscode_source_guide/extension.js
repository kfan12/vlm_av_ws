'use strict';
// AV Source Guide: shows local/kb/source_guide.html in a VS Code webview panel and wires it to the
// editor. The page itself carries the bridge (it checks for acquireVsCodeApi): a file and line
// reference in the page posts {type: 'open'}, the editor's "Reveal in Source Guide" posts
// {type: 'reveal'} to the page, and the page answers {type: 'revealed'}. The panel reloads when the
// build (local/kb/source_guide/build.sh, also run by the Stop hook) rewrites the page.
// Claude's changes: the Stop hook writes <git dir>/claude_changes/latest.json (the changed line
// ranges of the last turn and of the session, .claude/hooks/agent_changes.py). A new record is sent
// to the page, which marks the changed blocks and shows the first one; the page asks for each
// change's lines in the editor, where they are highlighted too.
// Review: the page and the editor's code lenses approve a change (agent_changes.py stages it in the
// git index), withdraw an approval, or revert a change (an undoable editor edit back to the base
// text, saved, then logged for Claude's next turn and the page rebuilt).
// Notes: the page sends a question, a change request or a comment anchored to blocks, wires, ports
// or lines; .claude/hooks/guide_notes.py keeps the threads in <git dir>/source_guide_notes/. A
// question is answered by a separate read-only `claude -p` run, a change request is typed into the
// terminal that runs Claude Code, a comment is only kept.
const vscode = require('vscode');
const cp = require('child_process');
const crypto = require('crypto');
const fs = require('fs');
const path = require('path');

const VIEW = 'avSourceGuide';
// the messages this extension understands; the page shows a "reload the window" banner when it
// needs a newer one (the page reloads by itself after a build, the extension only with the window)
// 1: open/reveal  2: changes  3: review (approve, revert)  4: notes
const PROTOCOL = 4;
const PAGE = 'local/kb/source_guide.html';

let panel = null;   // the one panel
let ready = false;  // the page posted 'ready' since its last load
let loadedAt = 0;   // when the shown page was read from disk
let queue = [];     // messages for the page, held until it is ready
let watcher = null;
let reloadTimer = null;
let ctx = null;            // the extension context (workspace state)
let changes = null;        // latest.json with a stale flag per file, or null
let changesFile = null;    // the path that is watched
let pendingFocus = null;   // the turn id the page has yet to show
let scope = 'turn';        // the scope the page shows, whose lines the editor highlights
const deco = {};           // decoration types by change kind

// The repo root: the setting, else the first folder at or above an open workspace folder or the
// active file that holds the page.
function findRoot() {
  const conf = vscode.workspace.getConfiguration('avSourceGuide').get('root');
  if (conf) return conf;
  const starts = (vscode.workspace.workspaceFolders || []).map(f => f.uri.fsPath);
  const ed = vscode.window.activeTextEditor;
  if (ed && ed.document.uri.scheme === 'file') starts.push(path.dirname(ed.document.uri.fsPath));
  for (let dir of starts) {
    for (;;) {
      if (fs.existsSync(path.join(dir, PAGE))) return dir;
      const up = path.dirname(dir);
      if (up === dir) break;
      dir = up;
    }
  }
  return null;
}

// The page with a content security policy added: its inline script and styles, the Google
// fonts it links, nothing else.
function pageHtml(root) {
  const file = root && path.join(root, PAGE);
  if (!file || !fs.existsSync(file)) {
    return `<!DOCTYPE html><html><body style="font-family: sans-serif; padding: 2em">
      <p>No ${PAGE} found. Open the vlm_av_ws folder, or set <code>avSourceGuide.root</code>,
      then build the page with <code>bash local/kb/source_guide/build.sh</code>.</p></body></html>`;
  }
  const csp = "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline' https://fonts.googleapis.com; " +
    'font-src https://fonts.gstatic.com; img-src data:;';
  const meta = `<meta http-equiv="Content-Security-Policy" content="${csp}">`;
  const html = fs.readFileSync(file, 'utf8');
  const at = html.search(/<meta charset[^>]*>/i);
  const out = at >= 0 ? html.replace(/(<meta charset[^>]*>)/i, `$1\n${meta}`) : meta + html;
  // a comment that changes on every load, so a rebuilt page that happens to be identical still reloads
  return `${out}\n<!-- loaded ${Date.now()} -->`;
}

function post(msg) {
  if (panel && ready) panel.webview.postMessage(msg);
  else queue.push(msg);
}

function load() {
  ready = false;
  loadedAt = Date.now();
  panel.webview.html = pageHtml(findRoot());
}

// The editor column next to the panel: a visible editor not in the panel's column, else the other
// one of the first two.
function editorColumn() {
  const pc = panel ? panel.viewColumn : undefined;
  const other = vscode.window.visibleTextEditors.find(e => e.viewColumn && e.viewColumn !== pc);
  if (other) return other.viewColumn;
  return pc === vscode.ViewColumn.One ? vscode.ViewColumn.Two : vscode.ViewColumn.One;
}

// Opens a repo-relative file from the page at a 1-based line; end, when given, is revealed too.
async function openSource(file, line, end, preserveFocus) {
  const root = findRoot();
  if (!root || typeof file !== 'string' || path.isAbsolute(file) || file.split('/').includes('..')) return;
  const target = path.join(root, file);
  if (!fs.existsSync(target)) {
    vscode.window.showWarningMessage(`Source guide: ${file} no longer exists; rebuild the guide.`);
    return;
  }
  const doc = await vscode.workspace.openTextDocument(vscode.Uri.file(target));
  const l = Math.max(0, Math.min(doc.lineCount - 1, (Number(line) || 1) - 1));
  const range = new vscode.Range(l, 0, l, 0);
  const ed = await vscode.window.showTextDocument(doc, { viewColumn: editorColumn(), selection: range, preserveFocus: !!preserveFocus });
  const e = Math.max(l, Math.min(doc.lineCount - 1, (Number(end) || 0) - 1));
  ed.revealRange(new vscode.Range(l, 0, e, 0), vscode.TextEditorRevealType.InCenterIfOutsideViewport);
  decorate();
}

// ---------------------------------------------------------------- Claude's changes

// <git dir>/claude_changes/latest.json; .git may be a file that names the directory (a worktree)
function findChangesFile(root) {
  if (!root) return null;
  let g = path.join(root, '.git');
  try {
    if (fs.statSync(g).isFile()) {
      const m = /^gitdir:\s*(.+)$/m.exec(fs.readFileSync(g, 'utf8'));
      if (!m) return null;
      g = path.resolve(root, m[1].trim());
    }
  } catch (e) { return null; }
  return path.join(g, 'claude_changes', 'latest.json');
}

const sha1 = (file) => { try { return crypto.createHash('sha1').update(fs.readFileSync(file)).digest('hex'); } catch (e) { return null; } };

// marks each file whose text is no longer the recorded one (edited since, or gone)
function markStale(data, root) {
  for (const part of [data.turn, data.session]) {
    for (const F of (part && part.files) || []) F.stale = sha1(path.join(root, F.f)) !== F.sha1;
  }
  return data;
}

function readChanges() {
  const root = findRoot();
  if (!changesFile || !fs.existsSync(changesFile)) return null;
  try {
    const data = JSON.parse(fs.readFileSync(changesFile, 'utf8'));
    if (data.version !== 1) return null;
    if (ctx && ctx.workspaceState.get('avSourceGuide.clearedAt') === data.written) return null;
    return markStale(data, root);
  } catch (e) { return null; }   // half written: the next change event reads it again
}

// a new record: send it; a new turn also opens the panel and shows its first change
function onChanges() {
  const data = readChanges();
  const turn = data && data.turn && data.turn.id;
  const follow = vscode.workspace.getConfiguration('avSourceGuide').get('followClaudeChanges');
  const isNew = turn && turn !== (ctx && ctx.workspaceState.get('avSourceGuide.shownTurn'));
  changes = data;
  if (isNew && follow) {
    pendingFocus = turn;
    if (!panel) { show(true); return; }   // the page asks for the record when it is ready
    if (!panel.visible) panel.reveal(undefined, true);
  }
  // the Stop hook rebuilt the page just before writing the record: show the new page first, so
  // the record's line ranges meet the blocks they were measured against (ready sends the record)
  const page = findRoot() && path.join(findRoot(), PAGE);
  let pageMtime = 0;
  try { pageMtime = fs.statSync(page).mtimeMs; } catch (e) { /* no page: nothing to reload */ }
  if (panel && pageMtime > loadedAt) {
    clearTimeout(reloadTimer);
    load();
    decorate();
    return;
  }
  sendChanges();
  decorate();
}

function sendChanges() {
  if (!panel) return;
  post({ type: 'changes', data: changes, focus: !!(pendingFocus && changes && changes.turn && changes.turn.id === pendingFocus) });
}

function watchChanges(root) {
  const file = findChangesFile(root);
  if (file === changesFile) return;
  if (changesFile) fs.unwatchFile(changesFile);
  changesFile = file;
  // polling: inotify on .git is unreliable on the WSL share and excluded by some watcher settings
  if (changesFile) fs.watchFile(changesFile, { interval: 1000 }, (cur, prev) => { if (cur.mtimeMs !== prev.mtimeMs) onChanges(); });
}

function decoTypes() {
  if (deco.add) return;
  const line = (color, ruler, msg) => vscode.window.createTextEditorDecorationType({
    isWholeLine: true, backgroundColor: new vscode.ThemeColor(color),
    overviewRulerColor: new vscode.ThemeColor(ruler), overviewRulerLane: vscode.OverviewRulerLane.Left,
    after: undefined, hoverMessage: msg,
  });
  deco.add = line('diffEditor.insertedLineBackground', 'editorOverviewRuler.addedForeground');
  deco.mod = line('diffEditor.insertedLineBackground', 'editorOverviewRuler.modifiedForeground');
  deco.ok = vscode.window.createTextEditorDecorationType({
    isWholeLine: true, borderColor: new vscode.ThemeColor('testing.iconPassed'), borderStyle: 'solid', borderWidth: '0 0 0 3px',
    overviewRulerColor: new vscode.ThemeColor('testing.iconPassed'), overviewRulerLane: vscode.OverviewRulerLane.Left,
  });
  deco.del = vscode.window.createTextEditorDecorationType({
    isWholeLine: true, borderColor: new vscode.ThemeColor('editorOverviewRuler.deletedForeground'),
    borderStyle: 'solid', borderWidth: '0 0 2px 0',
    overviewRulerColor: new vscode.ThemeColor('editorOverviewRuler.deletedForeground'), overviewRulerLane: vscode.OverviewRulerLane.Left,
  });
}

// highlights the changed lines of the shown scope in every visible editor of a changed file
function decorate() {
  decoTypes();
  const root = findRoot();
  const part = changes && (changes[scope] || changes.turn || changes.session);
  const byFile = new Map(((part && part.files) || []).filter(F => !F.stale).map(F => [F.f, F]));
  for (const ed of vscode.window.visibleTextEditors) {
    const rel = root && path.relative(root, ed.document.uri.fsPath).split(path.sep).join('/');
    const F = byFile.get(rel);
    const r = { add: [], mod: [], del: [], ok: [] };
    for (const h of (F && !ed.document.isDirty ? F.hunks : [])) {
      const md = new vscode.MarkdownString(h.k === 'del'
        ? `Claude removed ${h.n_old} line(s) below this line` + (h.old ? ':\n\n```\n' + h.old.join('\n') + '\n```' : '')
        : `Changed by Claude (${h.k === 'add' ? 'added' : `replaced ${h.n_old} line(s)`})` + (h.old && h.old.length ? ':\n\n```\n' + h.old.join('\n') + '\n```' : ''));
      const a = Math.max(0, h.a - 1), b = Math.max(a, h.b - 1);
      r[h.approved ? 'ok' : h.k].push({ range: new vscode.Range(a, 0, h.k === 'del' ? a : b, 0), hoverMessage: md });
    }
    for (const k of ['add', 'mod', 'del', 'ok']) ed.setDecorations(deco[k], r[k]);
  }
  lenses.fire();
}

// ---------------------------------------------------------------- review: approve, withdraw, revert

const lenses = new vscode.EventEmitter();

// "Approve | Revert" above each change of the shown scope (or "approved, withdraw" once approved)
const lensProvider = {
  onDidChangeCodeLenses: lenses.event,
  provideCodeLenses(doc) {
    const root = findRoot();
    const part = changes && (changes[scope] || changes.turn || changes.session);
    const rel = root && path.relative(root, doc.uri.fsPath).split(path.sep).join('/');
    const F = part && part.files.find(x => x.f === rel);
    if (!F || F.stale || doc.isDirty) return [];
    const out = [];
    for (const h of F.hunks) {
      const line = Math.max(0, Math.min(doc.lineCount - 1, h.k === 'del' ? h.a : h.a - 1));
      const range = new vscode.Range(line, 0, line, 0);
      const it = [{ f: F.f, id: h.id }];
      const what = h.k === 'del' ? `Claude removed ${h.n_old} line(s) below` : h.k === 'add' ? `Claude added ${h.n_new} line(s)` : `Claude changed ${h.n_new} line(s)`;
      if (h.approved) {
        out.push(new vscode.CodeLens(range, { title: `$(check) approved${h.staged ? ' and staged' : ''}`, command: '' }));
        out.push(new vscode.CodeLens(range, { title: 'Withdraw approval', command: 'avSourceGuide.review', arguments: ['unapprove', it] }));
      } else {
        out.push(new vscode.CodeLens(range, { title: what, command: '' }));
        out.push(new vscode.CodeLens(range, { title: '$(check) Approve', command: 'avSourceGuide.review', arguments: ['approve', it] }));
        out.push(new vscode.CodeLens(range, { title: '$(discard) Revert', command: 'avSourceGuide.review', arguments: ['revert', it] }));
      }
    }
    return out;
  },
};

// runs .claude/hooks/agent_changes.py CMD with a JSON request and resolves with its JSON answer
function reviewCall(cmd, req) {
  return new Promise((resolve, reject) => {
    const root = findRoot();
    const p = cp.spawn('python3', [path.join(root, '.claude/hooks/agent_changes.py'), cmd], { cwd: root });
    let out = '', err = '';
    p.stdout.on('data', (d) => { out += d; });
    p.stderr.on('data', (d) => { err += d; });
    p.on('error', reject);
    p.on('close', (code) => {
      try {
        const j = JSON.parse(out);
        if (j.error) reject(new Error(j.error)); else resolve(j);
      } catch (e) { reject(new Error(err.trim().split('\n').pop() || `agent_changes.py ${cmd} exited with ${code}`)); }
    });
    p.stdin.end(JSON.stringify(req));
  });
}

// the record's file entry and hunks for review items of one file, in the shown scope first
function entryOf(file, ids) {
  for (const sc of [scope, 'turn', 'session']) {
    const F = changes && changes[sc] && changes[sc].files.find(x => x.f === file);
    if (!F) continue;
    const hs = F.hunks.filter(h => ids.includes(h.id));
    if (hs.length) return { F, hs };
  }
  return null;
}

const byFile = (items) => {
  const m = new Map();
  for (const it of items) { if (!m.has(it.f)) m.set(it.f, []); m.get(it.f).push(it); }
  return m;
};
const where = (h) => h.k === 'del' ? `after L${h.a}` : h.a === h.b ? `L${h.a}` : `L${h.a}-${h.b}`;

// the base file's lines (no line ends), as Python's splitlines() counts them
function baseLines(F) {
  if (F.new_file) return [];
  const t = fs.readFileSync(path.join(changes.root, F.base), 'utf8').replace(/\r\n/g, '\n');
  const ls = t.split('\n');
  if (ls.length && ls[ls.length - 1] === '') ls.pop();
  return ls;
}

// puts the base text back for hunks hs of an open document: one undoable workspace edit
function revertEdit(doc, F, hs) {
  const old = baseLines(F);
  const eol = doc.eol === vscode.EndOfLine.CRLF ? '\r\n' : '\n';
  const n = doc.lineCount;   // counts the empty line after a final line end
  const endsWithEol = doc.getText().endsWith('\n');
  const real = endsWithEol ? n - 1 : n;  // lines as splitlines() counts them
  const edit = new vscode.WorkspaceEdit();
  for (const h of hs) {
    const back = old.slice(h.oa - 1, h.ob);
    if (h.k === 'del') {
      if (h.a < real || endsWithEol) edit.insert(doc.uri, new vscode.Position(h.a, 0), back.map(l => l + eol).join(''));
      else edit.insert(doc.uri, doc.lineAt(n - 1).range.end, eol + back.join(eol));
    } else if (h.b < real || endsWithEol) {
      edit.replace(doc.uri, new vscode.Range(h.a - 1, 0, h.b, 0), back.map(l => l + eol).join(''));
    } else {
      // the change reaches the last line, which has no line end
      const start = !back.length && h.a > 1 ? doc.lineAt(h.a - 2).range.end : new vscode.Position(h.a - 1, 0);
      edit.replace(doc.uri, new vscode.Range(start, doc.lineAt(n - 1).range.end), back.join(eol));
    }
  }
  return edit;
}

let building = null, buildAgain = false;
// rebuilds the page after a revert so its blocks match the code again (the panel reloads by itself)
function rebuildPage() {
  if (building) { buildAgain = true; return; }
  const root = findRoot();
  building = cp.spawn('bash', ['local/kb/source_guide/build.sh'], { cwd: root });
  let err = '';
  building.stderr.on('data', (d) => { err += d; });
  const done = new Promise((resolve) => building.on('close', (code) => resolve(code)));
  vscode.window.setStatusBarMessage('$(sync~spin) Source guide: rebuilding the page after the revert', done);
  done.then((code) => {
    building = null;
    if (buildAgain) { buildAgain = false; rebuildPage(); return; }
    if (code) vscode.window.showWarningMessage(`Source guide: the page build failed (${err.trim().split('\n').pop() || 'exit ' + code}); run bash local/kb/source_guide/build.sh`);
    const files = changes ? [...new Set([...(changes.turn ? changes.turn.files : []), ...(changes.session ? changes.session.files : [])].map(F => F.f))] : [];
    reviewCall('refresh', { files }).then(onChanges, () => onChanges());
  });
}

// approve | unapprove | revert a list of {f, id, fn} (fn: the function's name, for Claude's log)
async function review(action, items) {
  if (!changes || !items || !items.length) return;
  const groups = byFile(items);
  const notes = (its) => Object.fromEntries(its.filter(i => i.fn).map(i => [i.id, i.fn]));
  const errors = [];
  if (action === 'approve' || action === 'unapprove') {
    let staged = 0, marked = 0;
    for (const [file, its] of groups) {
      try {
        const r = await reviewCall(action, { file, ids: its.map(i => i.id), notes: notes(its) });
        staged += (r.staged || r.unstaged || []).length;
        marked += (r.marked || r.unmarked || []).length;
        errors.push(...(r.errors || []));
      } catch (e) { errors.push(`${file}: ${e.message}`); }
    }
    const verb = action === 'approve' ? 'Approved' : 'Withdrew approval of';
    vscode.window.setStatusBarMessage(`Source guide: ${verb} ${staged + marked} change(s)` +
      (action === 'approve' ? ` (${staged} staged in git${marked ? `, ${marked} only marked` : ''})` : ''), 6000);
  } else if (action === 'revert') {
    const lines = [];
    for (const [file, its] of groups) {
      const e = entryOf(file, its.map(i => i.id));
      if (e) for (const h of e.hs) lines.push(`${file} ${where(h)}${its.find(i => i.id === h.id && i.fn) ? ' (' + its.find(i => i.id === h.id).fn + ')' : ''}`);
    }
    if (!lines.length) return;
    const pick = await vscode.window.showWarningMessage(`Revert ${lines.length} change(s) of Claude?`,
      { modal: true, detail: lines.slice(0, 15).join('\n') + (lines.length > 15 ? `\n... and ${lines.length - 15} more` : '') +
        '\n\nThe base text is put back and the file saved; Ctrl+Z in the editor undoes it. Approved changes are unstaged first.' },
      'Revert');
    if (pick !== 'Revert') return;
    const root = findRoot();
    const cpp = new Set();
    for (const [file, its] of groups) {
      try {
        let e = entryOf(file, its.map(i => i.id));
        if (!e) continue;
        const approved = e.hs.filter(h => h.approved).map(h => h.id);
        if (approved.length) { await reviewCall('unapprove', { file, ids: approved }); changes = readChanges(); e = entryOf(file, its.map(i => i.id)); }
        const uri = vscode.Uri.file(path.join(root, file));
        if (e.F.new_file && e.hs.length === e.F.hunks.length) {
          // every line of a file Claude created: revert means delete it
          const we = new vscode.WorkspaceEdit();
          we.deleteFile(uri, { ignoreIfNotExists: true });
          await vscode.workspace.applyEdit(we);
        } else {
          const doc = await vscode.workspace.openTextDocument(uri);
          if (doc.isDirty) { errors.push(`${file}: has unsaved edits; save or discard them, then revert`); continue; }
          if (crypto.createHash('sha1').update(Buffer.from(doc.getText(), 'utf8')).digest('hex') !== e.F.sha1) {
            await reviewCall('refresh', { file });
            errors.push(`${file}: changed since the record; the record was recomputed, try again`);
            continue;
          }
          if (!(await vscode.workspace.applyEdit(revertEdit(doc, e.F, e.hs)))) { errors.push(`${file}: the editor refused the edit`); continue; }
          await doc.save();
        }
        await reviewCall('reverted', { file, hunks: e.hs, notes: notes(its) });
        const m = /^src\/([^/]+)\/.*\.(cpp|hpp|h|cc)$/.exec(file);
        if (m) cpp.add(m[1]);
      } catch (err) { errors.push(`${file}: ${err.message}`); }
    }
    if (cpp.size) vscode.window.showInformationMessage(`Source guide: reverted C++; rebuild with colcon build --symlink-install --packages-select ${[...cpp].join(' ')}`);
    rebuildPage();
  }
  if (errors.length) vscode.window.showWarningMessage('Source guide: ' + errors.slice(0, 4).join('; ') + (errors.length > 4 ? ` (+${errors.length - 4})` : ''));
  changes = readChanges();
  onChanges();
}

// opens the change of a file (the active editor's, else the first) as a diff against its base
async function showDiff(file, sc) {
  const part = changes && (changes[sc || scope] || changes.turn);
  const files = (part && part.files) || [];
  const root = findRoot();
  if (!file) {
    const ed = vscode.window.activeTextEditor;
    const rel = ed && root && path.relative(root, ed.document.uri.fsPath).split(path.sep).join('/');
    file = files.some(F => F.f === rel) ? rel : files.length && files[0].f;
  }
  const F = files.find(x => x.f === file);
  if (!F || !changes.root) { vscode.window.showInformationMessage('Source guide: no change recorded for this file.'); return; }
  const base = vscode.Uri.file(path.join(changes.root, F.base));
  const title = `${path.basename(F.f)} (${(sc || scope) === 'session' ? 'session' : 'last turn'}, Claude's change)`;
  await vscode.commands.executeCommand('vscode.diff', base, vscode.Uri.file(path.join(root, F.f)), title,
    { viewColumn: editorColumn(), preview: true });
}

function step(dir) {
  if (!changes) { vscode.window.showInformationMessage('Source guide: no change of Claude recorded.'); return; }
  show(true);
  post({ type: 'changeStep', dir });
}

function clearChanges() {
  if (changes && ctx) ctx.workspaceState.update('avSourceGuide.clearedAt', changes.written);
  changes = null;
  pendingFocus = null;
  sendChanges();
  decorate();
}

function watch(root) {
  if (watcher) watcher.dispose();
  watcher = null;
  if (!root) return;
  watcher = vscode.workspace.createFileSystemWatcher(new vscode.RelativePattern(vscode.Uri.file(root), PAGE));
  // the build writes the page in one go; wait for it to settle before reloading
  const later = () => {
    clearTimeout(reloadTimer);
    reloadTimer = setTimeout(() => { if (panel) load(); }, 600);
  };
  watcher.onDidChange(later);
  watcher.onDidCreate(later);
}

// ---------------------------------------------------------------- notes: ask, change, comment

let notesFile = null;          // <git dir>/source_guide_notes/threads.json, watched
const asking = new Map();      // thread id -> the read-only claude process answering it

// runs .claude/hooks/guide_notes.py CMD with a JSON request and resolves with its JSON answer
function notesCall(cmd, req) {
  return new Promise((resolve, reject) => {
    const root = findRoot();
    const p = cp.spawn('python3', [path.join(root, '.claude/hooks/guide_notes.py'), cmd], { cwd: root });
    let out = '', err = '';
    p.stdout.on('data', (d) => { out += d; });
    p.stderr.on('data', (d) => { err += d; });
    p.on('error', reject);
    p.on('close', (code) => {
      try {
        const j = JSON.parse(out);
        if (j.error) reject(new Error(j.error)); else resolve(j);
      } catch (e) { reject(new Error(err.trim().split('\n').pop() || `guide_notes.py ${cmd} exited with ${code}`)); }
    });
    p.stdin.end(JSON.stringify(req || {}));
  });
}

async function sendThreads() {
  if (!panel) return;
  try {
    const data = await notesCall('threads', {});
    post({ type: 'threads', data, running: [...asking.keys()] });
  } catch (e) { /* no store yet: nothing to show */ }
}

function watchNotes(root) {
  const cf = findChangesFile(root);
  const file = cf && path.join(path.dirname(path.dirname(cf)), 'source_guide_notes', 'threads.json');
  if (file === notesFile) return;
  if (notesFile) fs.unwatchFile(notesFile);
  notesFile = file;
  // Claude replies from the terminal by writing the store: show it as it arrives
  if (notesFile) fs.watchFile(notesFile, { interval: 1000 }, (cur, prev) => { if (cur.mtimeMs !== prev.mtimeMs) sendThreads(); });
}

// a separate read-only Claude run answers question thread id; its answer becomes the reply
async function runAsk(id) {
  const root = findRoot();
  const { prompt } = await notesCall('ask-prompt', { id });
  await notesCall('mark', { id, mark: 'seen' });
  const conf = vscode.workspace.getConfiguration('avSourceGuide');
  const args = ['-p', prompt, '--output-format', 'json', '--no-session-persistence',
    '--tools', 'Read,Grep,Glob,Bash',
    '--allowedTools', 'Read', 'Grep', 'Glob', 'Bash(python3 tools/avkit/kb_query.py:*)',
    // anything else is denied, not asked: nobody is there to answer a prompt
    '--permission-mode', 'dontAsk',
    '--settings', JSON.stringify({ disableAllHooks: true })];
  if (conf.get('askModel')) args.push('--model', conf.get('askModel'));
  const p = cp.spawn(conf.get('claudePath') || 'claude', args, { cwd: root, env: { ...process.env, CLAUDE_GUIDE_ASK: '1' }, stdio: ['ignore', 'pipe', 'pipe'] });
  asking.set(id, p);
  sendThreads();
  let out = '', err = '';
  p.stdout.on('data', (d) => { out += d; });
  p.stderr.on('data', (d) => { err += d; });
  const timer = setTimeout(() => p.kill('SIGTERM'), (conf.get('askTimeoutSec') || 300) * 1000);
  const done = new Promise((resolve) => {
    p.on('error', (e) => resolve({ code: -1, e }));
    p.on('close', (code, signal) => resolve({ code, signal }));
  });
  vscode.window.setStatusBarMessage(`$(sync~spin) Source guide: Claude is answering note #${id}`, done);
  const r = await done;
  clearTimeout(timer);
  const cancelled = asking.get(id) === null;
  asking.delete(id);
  let reply = null, error = null;
  try {
    const j = JSON.parse(out);
    if (j.is_error) error = j.result || 'the run ended with an error';
    else reply = j.result;
    if (reply && j.total_cost_usd) reply += `\n\n_(read-only run, ${j.num_turns} turn(s), $${Number(j.total_cost_usd).toFixed(2)})_`;
  } catch (e) {
    error = cancelled ? 'cancelled' : r.e ? `could not start claude (${r.e.message}); set avSourceGuide.claudePath`
      : r.signal ? `stopped after ${conf.get('askTimeoutSec') || 300} s` : (err.trim().split('\n').pop() || `claude exited with ${r.code}`);
  }
  if (reply) await notesCall('reply', { id, text: reply });
  else await notesCall('mark', { id, mark: 'failed', error });
  sendThreads();
}

// the terminal that runs Claude Code: the one picked before, else one to pick now
async function claudeTerminal() {
  const want = ctx && ctx.workspaceState.get('avSourceGuide.claudeTerminalPid');
  for (const t of vscode.window.terminals) if (want && (await t.processId) === want) return t;
  const ts = vscode.window.terminals;
  if (!ts.length) { vscode.window.showWarningMessage('Source guide: no terminal is open; start Claude Code in a terminal first.'); return null; }
  let t = ts.length === 1 ? ts[0] : null;
  if (!t) {
    const pick = await vscode.window.showQuickPick(ts.map((x, i) => ({ label: x.name, description: `terminal ${i + 1}`, t: x })),
      { placeHolder: 'Which terminal runs Claude Code? (remembered; "AV: Use This Terminal for Claude" changes it)' });
    if (!pick) return null;
    t = pick.t;
  }
  if (ctx) ctx.workspaceState.update('avSourceGuide.claudeTerminalPid', await t.processId);
  return t;
}

// a change request: the request file for Claude, one line typed into its terminal
async function runModify(id) {
  const { line } = await notesCall('request', { id });
  const t = await claudeTerminal();
  if (!t) { await notesCall('mark', { id, mark: 'failed', error: 'no Claude terminal chosen; the request is saved, send it again' }); return; }
  t.show(true);
  t.sendText(line, false);
  // a separate Enter, so the TUI does not take the line and the newline as one paste
  setTimeout(() => t.sendText('\r', false), 250);
}

async function onNote(m) {
  if (m.action === 'add') {
    const r = await notesCall('add', { kind: m.kind, anchor: m.anchor, text: m.text });
    sendThreads();
    if (m.kind === 'ask') await runAsk(r.thread.id);
    else if (m.kind === 'modify') await runModify(r.thread.id);
  } else if (m.action === 'say') {
    await notesCall('say', { id: m.id, text: m.text, kind: m.kind });
    sendThreads();
    if (m.kind === 'ask') await runAsk(m.id);
    else if (m.kind === 'modify') await runModify(m.id);
  } else if (m.action === 'status') {
    await notesCall('status', { id: m.id, status: m.status });
  } else if (m.action === 'delete') {
    const pick = await vscode.window.showWarningMessage(`Delete note #${m.id} and its replies?`, { modal: true }, 'Delete');
    if (pick !== 'Delete') return;
    await notesCall('delete', { id: m.id });
  } else if (m.action === 'cancel') {
    const p = asking.get(m.id);
    if (p) { asking.set(m.id, null); p.kill('SIGTERM'); }
  }
  sendThreads();
}

// Wires a new or restored panel: options, messages, the page and the file watcher.
function setup(p) {
  panel = p;
  ready = false;
  panel.webview.options = { enableScripts: true, localResourceRoots: [] };
  panel.webview.onDidReceiveMessage((m) => {
    if (!m || typeof m !== 'object') return;
    if (m.type === 'ready') {
      ready = true;
      panel.webview.postMessage({ type: 'ext', protocol: PROTOCOL });
      // the record first: a queued step needs it
      const q = queue.filter(x => x.type !== 'changes');
      queue = [];
      if (!changes) changes = readChanges();
      if (changes) sendChanges();
      sendThreads();
      for (const msg of q) panel.webview.postMessage(msg);
    } else if (m.type === 'open') {
      openSource(m.file, m.line, m.end, m.preserveFocus).catch(e => vscode.window.showErrorMessage(`Source guide: ${e.message}`));
    } else if (m.type === 'changesShown') {
      if (ctx && m.turn) ctx.workspaceState.update('avSourceGuide.shownTurn', m.turn);
      pendingFocus = null;
    } else if (m.type === 'scope') {
      scope = m.scope === 'session' ? 'session' : 'turn';
      decorate();
    } else if (m.type === 'note') {
      onNote(m).catch(e => { vscode.window.showErrorMessage(`Source guide: ${e.message}`); sendThreads(); });
    } else if (m.type === 'review') {
      review(m.action, m.items).catch(e => vscode.window.showErrorMessage(`Source guide: ${e.message}`));
    } else if (m.type === 'diff') {
      showDiff(m.file, m.scope).catch(e => vscode.window.showErrorMessage(`Source guide: ${e.message}`));
    } else if (m.type === 'revealed' && !m.ok) {
      vscode.window.showInformationMessage(`Source guide: ${m.file} is not in the guide (not part of a node, or added since the last build).`);
    }
  });
  panel.onDidDispose(() => {
    panel = null;
    ready = false;
    queue = [];
    if (watcher) watcher.dispose();
    watcher = null;
  });
  const root = findRoot();
  watch(root);
  watchChanges(root);
  watchNotes(root);
  load();
}

// Shows the panel, creating it beside the active editor when there is none.
function show(preserveFocus) {
  if (panel) {
    panel.reveal(undefined, preserveFocus);
    return;
  }
  const p = vscode.window.createWebviewPanel(VIEW, 'Source Guide',
    { viewColumn: vscode.ViewColumn.Beside, preserveFocus },
    { enableScripts: true, retainContextWhenHidden: true, localResourceRoots: [] });
  setup(p);
}

// Shows the function under the cursor of the active editor in the panel.
function reveal() {
  const ed = vscode.window.activeTextEditor;
  if (!ed || ed.document.uri.scheme !== 'file') {
    vscode.window.showInformationMessage('Source guide: open a source file first.');
    return;
  }
  const root = findRoot();
  const rel = root && path.relative(root, ed.document.uri.fsPath).split(path.sep).join('/');
  if (!rel || rel.startsWith('..') || path.isAbsolute(rel)) {
    vscode.window.showInformationMessage('Source guide: this file is outside the workspace of the guide.');
    return;
  }
  show(true);
  post({ type: 'reveal', file: rel, line: ed.selection.active.line + 1 });
}

function activate(context) {
  ctx = context;
  watchChanges(findRoot());
  changes = readChanges();
  // a record written while the window was closed is shown when the panel opens (or is restored;
  // opening one here could race the restore and leave two panels)
  if (changes && changes.turn && changes.turn.id !== context.workspaceState.get('avSourceGuide.shownTurn') &&
      vscode.workspace.getConfiguration('avSourceGuide').get('followClaudeChanges')) pendingFocus = changes.turn.id;
  context.subscriptions.push(
    vscode.commands.registerCommand('avSourceGuide.nextChange', () => step(1)),
    vscode.commands.registerCommand('avSourceGuide.prevChange', () => step(-1)),
    vscode.commands.registerCommand('avSourceGuide.showChangeDiff', () => showDiff().catch(e => vscode.window.showErrorMessage(`Source guide: ${e.message}`))),
    vscode.commands.registerCommand('avSourceGuide.clearChanges', clearChanges),
    vscode.commands.registerCommand('avSourceGuide.useTerminal', async () => {
      const t = vscode.window.activeTerminal;
      if (!t) { vscode.window.showInformationMessage('Source guide: focus the terminal that runs Claude Code first.'); return; }
      await ctx.workspaceState.update('avSourceGuide.claudeTerminalPid', await t.processId);
      vscode.window.showInformationMessage(`Source guide: change requests go to the terminal "${t.name}".`);
    }),
    { dispose: () => { if (notesFile) fs.unwatchFile(notesFile); for (const p of asking.values()) if (p) p.kill('SIGTERM'); } },
    vscode.commands.registerCommand('avSourceGuide.review', (action, items) => review(action, items).catch(e => vscode.window.showErrorMessage(`Source guide: ${e.message}`))),
    vscode.languages.registerCodeLensProvider({ scheme: 'file' }, lensProvider),
    vscode.window.onDidChangeVisibleTextEditors(decorate),
    // an edit moves lines: drop the marks of an unsaved file, check the record again on save
    vscode.workspace.onDidChangeTextDocument((e) => { if (e.contentChanges.length) decorate(); }),
    vscode.workspace.onDidSaveTextDocument(() => { if (changes) { markStale(changes, findRoot()); sendChanges(); decorate(); } }),
    { dispose: () => { if (changesFile) fs.unwatchFile(changesFile); } },
    vscode.commands.registerCommand('avSourceGuide.open', () => show(false)),
    vscode.commands.registerCommand('avSourceGuide.reveal', reveal),
    vscode.commands.registerCommand('avSourceGuide.reload', () => { if (panel) load(); else show(false); }),
    // a panel left open reopens after a window reload; the page restores its place from setState
    vscode.window.registerWebviewPanelSerializer(VIEW, { deserializeWebviewPanel: async (p) => setup(p) }),
    { dispose: () => { if (watcher) watcher.dispose(); } },
  );
}

function deactivate() {}

module.exports = { activate, deactivate };
