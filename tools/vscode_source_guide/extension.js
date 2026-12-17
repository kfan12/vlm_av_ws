'use strict';
// AV Source Guide: shows local/kb/source_guide.html in a VS Code webview panel and wires it to the
// editor. The page itself carries the bridge (it checks for acquireVsCodeApi): a file and line
// reference in the page posts {type: 'open'}, the editor's "Reveal in Source Guide" posts
// {type: 'reveal'} to the page, and the page answers {type: 'revealed'}. The panel reloads when the
// build (local/kb/source_guide/build.sh, also run by the Stop hook) rewrites the page.
const vscode = require('vscode');
const fs = require('fs');
const path = require('path');

const VIEW = 'avSourceGuide';
const PAGE = 'local/kb/source_guide.html';

let panel = null;   // the one panel
let ready = false;  // the page posted 'ready' since its last load
let queue = [];     // messages for the page, held until it is ready
let watcher = null;
let reloadTimer = null;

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

// Opens a repo-relative file from the page at a 1-based line.
async function openSource(file, line) {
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
  const ed = await vscode.window.showTextDocument(doc, { viewColumn: editorColumn(), selection: range });
  ed.revealRange(range, vscode.TextEditorRevealType.InCenterIfOutsideViewport);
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
      const q = queue;
      queue = [];
      for (const msg of q) panel.webview.postMessage(msg);
    } else if (m.type === 'open') {
      openSource(m.file, m.line).catch(e => vscode.window.showErrorMessage(`Source guide: ${e.message}`));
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
  context.subscriptions.push(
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
