#!/bin/bash
# Rebuild local/kb/source_guide.html from the code: extract every function per node with the
# comment above it (docparse.py), merge the node write-ups in descriptions.py, derive each
# function's block (inputs, outputs and the functions at the other end of every wire: flow.py,
# from libclang for C++ and ast for Python), collect every parameter's value per setup
# (params.py: code default, parameter YAML, launch override), build the layered model of the
# model view (hier.py: system, groups, nodes, functions, each with its signal wires), and write the page. Run after adding a node, file or function; the build prints any function without
# a comment, any cycle step that no longer resolves and any wiring gap.
# The C++ wiring needs the clang Python bindings (pip3 install --user clang==20.1.5, matching
# the system libclang-20); without them the build reuses flow_cache/ and reports the gap.
set -euo pipefail
cd "$(dirname "$0")"
python3 extract.py
python3 build.py "$@"
