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
The repo root is the `avSourceGuide.root` setting, or the first folder at or above an open workspace folder or the active file that holds the page.
