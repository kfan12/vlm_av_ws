# AV Source Guide for VS Code

Shows `local/kb/source_guide.html` (node pages, function blocks and the Simulink-like model view) in a VS Code panel, wired to the editor.

## Install

```bash
bash tools/vscode_source_guide/install.sh   # from a terminal of the VS Code WSL window
```

Then run "Developer: Reload Window".
Run the script again after editing the extension; `--uninstall` removes it.
No Node is needed: `pack.py` builds the `.vsix`.

## Use

- **AV: Open Source Guide** opens the panel beside the editor.
- In the panel, every file and line reference is a link that opens the file at that line.
  Double-click a line of a function's source pane to open the editor at that line.
  A function level of the model view has an "Open in the editor" button.
- **AV: Reveal in Source Guide** (editor context menu, `Ctrl+Alt+G`) shows the function under the cursor.
  In the model view it opens that function's level when it has one; otherwise it opens the function block with the line marked.
- The panel reloads by itself when the build rewrites the page, follows the editor's light or dark theme, and reopens where it was after a window reload.

## Claude's changes

When a Claude Code turn ends, the panel shows what that turn changed.
The Stop hook writes the record (`.git/claude_changes/latest.json`, from `.claude/hooks/agent_changes.py`) right after it rebuilds the page.
The panel then opens beside the editor and shows the level that holds the first changed function, with that block selected and outlined in magenta, and opens its lines in the editor.
Keyboard focus stays where it was, so typing in the terminal is not interrupted.

- In the model view a changed function has a solid magenta outline and a filled Δ; every level above it (function, node, group) has a dashed outline and a hollow dot, so the change can be found from the System level down.
- In the editor the changed lines have the diff colours; hovering one shows the lines it replaced.
  A removed range is a line under the place it was.
  The marks disappear from a file once it is edited after the record.
- In the panel, the bar above the views counts the changes, switches between the last turn and the whole session, steps through them, lists them, and opens a diff.
  A function's source pane marks its changed lines, the function list tags changed functions, and the node index marks a node that holds a change.
- **AV: Next Change of Claude** / **AV: Previous Change of Claude** (`Ctrl+Alt+]` / `Ctrl+Alt+[`) step through the changes: model block and editor lines together.
- **AV: Show Claude's Change as a Diff** opens the active file's change (or the first one) as a diff against its base.
- **AV: Clear Claude's Changes** hides the record until the next turn changes something.
- Setting `avSourceGuide.followClaudeChanges` (default on): off keeps the marks but does not open anything by itself.

## Approving and reverting

![Claude's changes in the model view, with the change bar](../../docs/snapshots/source_guide_changes.png)

Every change can be approved or reverted from the graph, from the change bar or from the editor.

- **In the model view** select a changed block: the panel under the diagram lists its changes (its own lines and, through the model, its callees) with **Approve**, **Revert** and **Withdraw approvals**.
  With no block selected the strip acts on the level shown, so a node or group level reviews everything inside it.
- **In the change bar** the current change and each listed change have ✓ (approve) and ↶ (revert); "Approve all" and "Revert all" act on the whole scope.
- **In the editor** a code lens above each change reads "Approve | Revert", or "approved, Withdraw approval".
- **Approve** stages that change, and only that change, in the git index (`git apply --cached` of a patch built from the base), so `git diff --cached` is what you approved and `git diff` what is still open.
  A gitignored file, or a change whose patch does not apply to the index, is only marked approved; the status bar says which.
  An approved block turns green (✓), and so does a level once everything inside it is approved.
- **Revert** asks for confirmation, unstages an approved change first, puts the base text back as one editor edit and saves the file; Ctrl+Z undoes it.
  A file Claude created is deleted when all of it is reverted.
  It refuses a file with unsaved edits or one that changed since the record (the record is recomputed; try again).
  The page is rebuilt in the background so its blocks match the code again, and a reverted C++ file brings a reminder to run `colcon build` for its package.
- At your next prompt Claude is told what you approved and reverted (the `turn-start` hook prints it), so it does not reapply a reverted change.

The review state lives next to the record: `review.json` (approved change ids) and `review_log.jsonl` (every action).
A change is identified by its file and its text before and after, so an approval survives an edit above it that moves its lines.

## Notes: ask, change, comment

![The Notes drawer beside the model view](../../docs/snapshots/source_guide_notes.png)

Right-click a block, a wire, a port, or lines selected in a function's source pane (Ctrl+right-click adds to the selection), or use **✎ Note** in the model bar for the selected block or the level shown.
The note card offers three actions:

- **Ask Claude**: a separate read-only Claude run answers in the panel.
  It is `claude -p` with Read, Grep, Glob and `python3 tools/avkit/kb_query.py` only, in `dontAsk` mode (anything else is denied), without hooks and without a saved session.
  It sees the repo's `CLAUDE.md` files and the anchored source, not your terminal conversation; each question is a model call (about $0.30 and 15 s on this repo).
  Settings: `avSourceGuide.claudePath`, `avSourceGuide.askModel`, `avSourceGuide.askTimeoutSec`.
- **Ask Claude to change**: the request is written to a file and one line, `Do the source-guide request in .git/source_guide_notes/requests/N.md`, is typed into the terminal that runs Claude Code (picked once, or with **AV: Use This Terminal for Claude**).
  When Claude is busy, Claude Code queues the line until its turn ends.
  Claude answers the thread with `python3 .claude/hooks/guide_notes.py reply N "..."` (the Stop hook asks for it once), and its edits show up on the same blocks for approve or revert.
- **Comment**: kept in the panel; Claude sees new comments once, at your next prompt, and acts on them only when asked.
  A comment's thread can later be turned into a question or a change request.

The **💬 Notes** drawer lists the threads with their status marks: 📨 sent, 👀 seen by Claude, 🛠️ files changed, ✅ answered, ⚠️ failed.
Each anchor chip shows its block, wire or lines; Claude's `file:line` references open the editor.
In the model a block with open notes has a 💬 count, a noted wire is dotted, a noted port label is underlined.
Anchors follow a function by its name when its lines move; one whose function is gone is struck through.
The threads are private: `.git/source_guide_notes/` (`threads.json`, `requests/`), never committed.

What counts as a change: every file whose modification time is after the start of the turn (or the session) and whose text differs from its base.
The base is a snapshot taken when the turn began (the `UserPromptSubmit` hook) for a file that differed from HEAD then, otherwise the file at that HEAD.
So your own uncommitted edits made before the turn are not counted, edits Claude makes through the shell or a subagent are, and a commit made during the turn does not hide one.
Edits you make in the same files while the turn runs cannot be told apart and count as Claude's.
A turn that changes nothing keeps the last record.
The panel's marks need the page to be built from the changed text; the Stop hook rebuilds it first, and the bar says when a page is older than a change.

## How it fits together

The page carries the bridge itself (`local/kb/source_guide/template.html`, the "VS Code panel" section and `srcRef`).
It is active only when `acquireVsCodeApi` exists, so the page in a browser is unchanged.
`extension.js` adds a content security policy, loads the page and answers the page's messages.
The page reloads by itself after every build, the extension only with the window: when the page needs a message the running extension does not know, it shows a "reload the window" banner.
A change that adds a message raises `PROTOCOL` in `extension.js` and `NEED_PROTOCOL` in `template.html` together, and the version in `package.json`.
The repo root is the `avSourceGuide.root` setting, or the first folder at or above an open workspace folder or the active file that holds the page.
