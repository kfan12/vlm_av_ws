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
if [ "${1:-}" = "--uninstall" ]; then
  code --uninstall-extension "$ID"
  exit 0
fi
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
python3 pack.py "$out/av-source-guide.vsix"
code --install-extension "$out/av-source-guide.vsix" --force
echo "installed $ID; run 'Developer: Reload Window', then 'AV: Open Source Guide'"
