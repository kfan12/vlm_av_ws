#!/bin/bash
# Install (or reinstall after an edit) the AV Source Guide extension into the VS Code server of
# this WSL distro: pack it into a .vsix with pack.py, then `code --install-extension`.
# Run from a terminal of the VS Code WSL window (that is where `code` reaches the server), then
# run "Developer: Reload Window". --uninstall removes it.
set -euo pipefail
cd "$(dirname "$0")"
ID=local.av-source-guide
if ! command -v code >/dev/null; then
  echo "install.sh: no 'code' command; run it from a terminal of the VS Code WSL window" >&2
  exit 1
fi
# A shell that outlived a window reload (a long-running agent session, say) still names the old
# window's IPC socket, which is gone; any live socket reaches the same WSL server, so take the newest.
if [ -n "${VSCODE_IPC_HOOK_CLI:-}" ] && [ ! -S "$VSCODE_IPC_HOOK_CLI" ]; then
  live=$(find "/run/user/$(id -u)" -maxdepth 1 -name 'vscode-ipc-*.sock' -type s -printf '%T@ %p\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2-)
  if [ -n "$live" ]; then
    echo "install.sh: $VSCODE_IPC_HOOK_CLI is gone (the window was reloaded); using $live" >&2
    export VSCODE_IPC_HOOK_CLI="$live"
  fi
fi
if [ "${1:-}" = "--uninstall" ]; then
  code --uninstall-extension "$ID"
  exit 0
fi
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
python3 pack.py "$out/av-source-guide.vsix"
code --install-extension "$out/av-source-guide.vsix" --force
echo "installed $ID; run 'Developer: Reload Window', then 'AV: Open Source Guide'"
