#!/bin/bash
# Rebuild local/kb/source_guide.html from the code: extract every function per node,
# merge descriptions.py, derive each function's block (inputs, outputs and the functions at
# the other end of every wire: flow.py, from libclang for C++ and ast for Python), and write
# the page. Run after adding a node, file or function; the build prints any function without
# a description, any cycle step that no longer resolves and any wiring gap.
# The C++ wiring needs the clang Python bindings (pip3 install --user clang==20.1.5, matching
# the system libclang-20); without them the build reuses flow_cache/ and reports the gap.
set -euo pipefail
cd "$(dirname "$0")"
python3 extract.py
python3 build.py "$@"
