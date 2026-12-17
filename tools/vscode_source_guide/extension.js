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
const vscode = require('vscode');
const crypto = require('crypto');
const fs = require('fs');
const path = require('path');

const VIEW = 'avSourceGuide';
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
    const r = { add: [], mod: [], del: [] };
    for (const h of (F && !ed.document.isDirty ? F.hunks : [])) {
      const md = new vscode.MarkdownString(h.k === 'del'
        ? `Claude removed ${h.n_old} line(s) below this line` + (h.old ? ':\n\n```\n' + h.old.join('\n') + '\n```' : '')
        : `Changed by Claude (${h.k === 'add' ? 'added' : `replaced ${h.n_old} line(s)`})` + (h.old && h.old.length ? ':\n\n```\n' + h.old.join('\n') + '\n```' : ''));
      const a = Math.max(0, h.a - 1), b = Math.max(a, h.b - 1);
      r[h.k].push({ range: new vscode.Range(a, 0, h.k === 'del' ? a : b, 0), hoverMessage: md });
    }
    for (const k of ['add', 'mod', 'del']) ed.setDecorations(deco[k], r[k]);
  }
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

// Wires a new or restored panel: options, messages, the page and the file watcher.
function setup(p) {
  panel = p;
  ready = false;
  panel.webview.options = { enableScripts: true, localResourceRoots: [] };
  panel.webview.onDidReceiveMessage((m) => {
    if (!m || typeof m !== 'object') return;
    if (m.type === 'ready') {
      ready = true;
      // the record first: a queued step needs it
      const q = queue.filter(x => x.type !== 'changes');
      queue = [];
      if (!changes) changes = readChanges();
      if (changes) sendChanges();
      for (const msg of q) panel.webview.postMessage(msg);
    } else if (m.type === 'open') {
      openSource(m.file, m.line, m.end, m.preserveFocus).catch(e => vscode.window.showErrorMessage(`Source guide: ${e.message}`));
    } else if (m.type === 'changesShown') {
      if (ctx && m.turn) ctx.workspaceState.update('avSourceGuide.shownTurn', m.turn);
      pendingFocus = null;
    } else if (m.type === 'scope') {
      scope = m.scope === 'session' ? 'session' : 'turn';
      decorate();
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
