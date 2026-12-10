#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/../check_lib.sh"
python3 tools/avkit/kb_index.py --check > /dev/null || bad "kb_index.py --check fails (run it for the list)"
table=$(python3 tools/avkit/kb_index.py --table) || bad "kb_index.py --table failed"
[ "$(wc -l <<<"$table")" -gt 20 ] || bad "the code map has fewer rows than expected"
# shellcheck disable=SC2016  # the backticks are the table's literal Markdown
grep -q 'node `aeb_node`' <<<"$table" || bad "the code map has no aeb_node row"
python3 tools/avkit/kb_index.py --show aeb_node | grep -q 'subscribes' || bad "--show no longer prints a node's topics"
# the skill must not grow a hand-written code map again
[ "$(grep -c '^| `' "$SKILL_MD")" -le 2 ] || bad "the skill carries a hand table again; the map lives in local/kb/index.yaml"
need_file local/kb/source_guide.html local/kb/architecture.html local/kb/decisions.md local/plans/README.md local/plans/lidar/README.md local/notes/av_upgrade.pdf
# step 1 reads the data behind the generated pages, not the HTML: the commands it gives must still work
need_file local/kb/source_guide/extracted.json local/kb/source_guide/descriptions.py local/kb/source_guide/build.sh local/kb/architecture/layout.py
python3 - <<'EOF' || bad "extracted.json no longer has the nodes[].files / files[].items[name,line,end,kind] layout step 1 reads"
import json
d = json.load(open('local/kb/source_guide/extracted.json'))
assert d['nodes']['aeb_node']['files']
f = d['nodes']['aeb_node']['files'][0]
assert all(k in i for i in d['files'][f]['items'] for k in ('name', 'line', 'kind'))
assert any('end' in i for i in d['files'][f]['items'])
EOF
need_grep "^    'aeb_node': \{" local/kb/source_guide/descriptions.py
need_grep "'flow': \[" local/kb/source_guide/descriptions.py
need_grep "::" local/kb/source_guide/descriptions.py
for v in REMAPS ONLY_IN NOTES; do need_grep "^$v = " local/kb/architecture/layout.py; done
need_grep 'functions without description' local/kb/source_guide/build.py
# the queries step 1 gives must answer
for q in "node aeb_node" "fn AebNode::tick" "callers check_corridor --depth 2" "topic /cmd_vel --setup acc" "param brake_ttc_sec" \
         "route lane_node control_arbiter_node --setup acc" "search corridor"; do
    read -ra args <<< "$q"
    python3 tools/avkit/kb_query.py "${args[@]}" > /dev/null 2>&1 || bad "kb_query.py $q fails"
done
skill_says 'tools/avkit/kb_query.py node'
# step 1 rebuilds the map before reading it: the build must re-extract first, and extracted.json must be written before a gap exits 1
skill_says '^bash local/kb/source_guide/build.sh +# rebuild the map first'
need_grep '^python3 extract.py$' local/kb/source_guide/build.sh
[ "$(grep -n '^python3 extract.py$' local/kb/source_guide/build.sh | cut -d: -f1)" -lt "$(grep -n '^python3 build.py' local/kb/source_guide/build.sh | cut -d: -f1)" ] \
    || bad "build.sh no longer runs extract.py before build.py"
grep -q "extracted.json" local/kb/source_guide/extract.py || bad "extract.py no longer writes extracted.json"
done_
