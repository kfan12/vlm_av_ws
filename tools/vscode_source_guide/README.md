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

## How it fits together

The page carries the bridge itself (`local/kb/source_guide/template.html`, the "VS Code panel" section and `srcRef`).
It is active only when `acquireVsCodeApi` exists, so the page in a browser is unchanged.
`extension.js` adds a content security policy, loads the page and answers the page's messages.
The repo root is the `avSourceGuide.root` setting, or the first folder at or above an open workspace folder or the active file that holds the page.
