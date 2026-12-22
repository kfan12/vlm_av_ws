#!/bin/bash
# shellcheck disable=SC2016  # test cases and fixtures are literal text: their $ and backticks must not expand here
# Tests of .claude/hooks/hook.py. Hermetic: every case runs against a scratch repository
# (VLM_AV_WS) and a scratch marker directory (VLM_AV_HOOK_TMP); the real workspace is
# only read. One PASS or FAIL line per case, exit 1 on any failure.
#   bash .claude/hooks/tests/run.sh [-v]
HOOK="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/hook.py"
REAL_WS="$(cd "$(dirname "$HOOK")/../.." && pwd)"
VERBOSE=${1:-}
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
export VLM_AV_WS="$T/ws" VLM_AV_HOOK_TMP="$T/tmp"
# only the fake simulator process below counts, so a real simulator running meanwhile does not break the cases
export VLM_AV_SIM_PROCS="hooktest_sim_$$"
# the same for the simulator lock and the Gazebo process the guard looks for
export VLM_AV_SIM_LOCK="$T/sim.lock" VLM_AV_GZ_PROCS="hooktest_gz_$$ (sim|gazebo)"
mkdir -p "$VLM_AV_WS" "$VLM_AV_HOOK_TMP"
EM=$(printf '\xe2\x80\x94')
pass=0; fail=0

# case NAME WANT_RC JSON ENTRY [GREP]: run one hook entry, compare the exit code and
# optionally require a pattern in its output
case_() {
    local name=$1 want=$2 json=$3 entry=$4 pat=${5:-}
    local out rc
    out=$(printf '%s' "$json" | python3 "$HOOK" "$entry" 2>&1); rc=$?
    # the pattern '^$' means "no output at all" (grep sees no line in an empty string)
    if [ "$rc" = "$want" ] && { [ -z "$pat" ] || { [ "$pat" = '^$' ] && [ -z "$out" ]; } || printf '%s' "$out" | grep -qE -- "$pat"; }; then
        pass=$((pass + 1)); echo "PASS  $name"
    else
        fail=$((fail + 1)); echo "FAIL  $name (rc=$rc, want $want${pat:+, pattern '$pat'})"; printf '%s\n' "$out" | sed 's/^/      /' | head -12
    fi
    [ -n "$VERBOSE" ] && printf '%s\n' "$out" | sed 's/^/      /' | head -6
    return 0
}
check() {  # check NAME COMMAND...: a plain assertion
    local name=$1; shift
    if "$@" >/dev/null 2>&1; then pass=$((pass + 1)); echo "PASS  $name"; else fail=$((fail + 1)); echo "FAIL  $name"; fi
}
edit() { printf '{"tool_name":"%s","tool_input":{"file_path":"%s","%s":"%s"}}' "$1" "$2" "$3" "$4"; }
bash_() { python3 -c 'import json,sys; print(json.dumps({"tool_name": sys.argv[1], "tool_input": {"command": sys.argv[2]}}))' "$1" "$2"; }

# ---------------------------------------------------------------- scratch workspace
cd "$VLM_AV_WS" || exit 1
git init -q . && git config user.email t@t && git config user.name t
mkdir -p src/pkg/src scripts tools/avkit local/notes local/kb local/plans docs/baselines/lap1 .claude/hooks build/pkg
printf 'local/\nbuild/\n' > .gitignore
echo 'int a;' > src/pkg/src/a.cpp
printf '#!/bin/bash\necho run\n' > scripts/run.sh; chmod +x scripts/run.sh
printf '# sourced helper\nf() { :; }\n' > scripts/_common.sh
# stand-in for the parameter check: fails for a file whose name contains "bad"
printf '#!/bin/bash\ncase "$2" in *bad*) echo "mismatch in $2"; exit 1;; esac\nexit 0\n' > scripts/check_param_sync.sh
printf '# notes\n\n## 1. Status\n\n| Step | State |\n| --- | --- |\n| L0 spike | Done |\n| O1 truck overtake | In progress |\n\n## 2. Other\n\n| x | y |\n| --- | --- |\n| not | status |\n' > local/notes/lidar_implementation.md
printf '# notes\n\n## 1. Status\n\n| Part | State |\n| --- | --- |\n| Day 16 AEB | Built |\n' > local/notes/aeb_status_and_lessons.md
git add -A && git commit -qm init
W="//wsl.localhost/Ubuntu-22.04$VLM_AV_WS"   # how a path arrives from the Windows side

# ---------------------------------------------------------------- post-edit: lint
case_ 'em dash in a shipped file is refused'            2 "$(echo "int b; // x $EM y" >> src/pkg/src/a.cpp; edit Edit "$W/src/pkg/src/a.cpp" new_string 'x')" post-edit 'em dash'
git checkout -q src/pkg/src/a.cpp
case_ 'legacy-free shipped file passes'                 0 "$(edit Edit "$W/src/pkg/src/a.cpp" new_string 'int c;')" post-edit
echo '# per Day 16 of the plan' >> scripts/run.sh
case_ 'plan reference in a shipped file is refused'     2 "$(edit Edit "$W/scripts/run.sh" new_string 'x')" post-edit 'plan reference'
git checkout -q scripts/run.sh
echo '# see L5 task 8' >> scripts/run.sh
case_ 'step wording with a context word is refused'     2 "$(edit Edit "$W/scripts/run.sh" new_string 'x')" post-edit 'plan reference'
git checkout -q scripts/run.sh
echo 'L2 = dx * dx + dy * dy  # squared length' > tools/avkit/geom.py
case_ 'a variable named L2 is not a step reference'     0 "$(edit Write "$W/tools/avkit/geom.py" content 'x')" post-edit
echo "old note $EM kept" > local/notes/old.md
case_ 'legacy em dash in a note is not re-reported'     0 "$(edit Edit "$W/local/notes/old.md" new_string 'a new plain line, see local/plans/day16.md')" post-edit
case_ 'em dash added to a note is refused'              2 "$(edit Edit "$W/local/notes/old.md" new_string "new $EM line")" post-edit 'em dash'
case_ 'a path outside the workspace is ignored'         0 "$(edit Write "C:\\\\Users\\\\x\\\\notes.md" content "a $EM b")" post-edit

# ---------------------------------------------------------------- post-edit: file mode follows git
chmod -x scripts/run.sh
case_ 'edit of a tracked executable'                    0 "$(edit Edit "$W/scripts/run.sh" new_string 'x')" post-edit
check 'mode restored where git records 100755'          test -x scripts/run.sh
case_ 'edit of a tracked sourced file'                  0 "$(edit Edit "$W/scripts/_common.sh" new_string 'x')" post-edit
check 'mode left alone where git records 100644'        test ! -x scripts/_common.sh
printf '#!/usr/bin/env python3\nprint(1)\n' > tools/avkit/new_tool.py
case_ 'new file with a shebang'                         0 "$(edit Write "$W/tools/avkit/new_tool.py" content 'x')" post-edit
check 'new shebang file becomes executable'             test -x tools/avkit/new_tool.py
printf 'x = 1\n' > tools/avkit/module.py
case_ 'new file without a shebang'                      0 "$(edit Write "$W/tools/avkit/module.py" content 'x')" post-edit
check 'new module stays non-executable'                 test ! -x tools/avkit/module.py
check 'no mode change shows in git'                     test -z "$(git diff --summary)"

# ---------------------------------------------------------------- post-edit: parameter check wiring, frontmatter
touch src/pkg/bad_params.yaml
case_ 'parameter mismatch is reported'                  2 "$(edit Edit "$W/src/pkg/bad_params.yaml" new_string 'x')" post-edit 'check_param_sync'
rm src/pkg/bad_params.yaml
mkdir -p .claude/agents
printf -- '---\nname: x\ndescription: says: this\n---\nbody\n' > .claude/agents/x.md
case_ 'frontmatter with an unquoted ": " is refused'    2 "$(edit Write "$W/.claude/agents/x.md" content 'x')" post-edit 'frontmatter'
printf -- '---\nname: x\ndescription: "says: this"\n---\nbody\n' > .claude/agents/x.md
case_ 'valid frontmatter passes'                        0 "$(edit Write "$W/.claude/agents/x.md" content 'x')" post-edit

# ---------------------------------------------------------------- guard-edit (the real rule file)
case_ 'generated page: denied'                          2 "$(edit Edit "$W/local/kb/architecture.html" new_string 'x')" guard-edit 'generated page'
case_ 'baseline session file: denied'                   2 "$(edit Write "$W/docs/baselines/lap1/metrics.json" content 'x')" guard-edit 'baseline'
case_ 'baselines README: allowed'                       0 "$(edit Edit "$W/docs/baselines/README.md" new_string 'x')" guard-edit
case_ 'recorded session: denied'                        2 "$(edit Write "$W/data/av_laps/s1/odom.jsonl" content 'x')" guard-edit 'evidence'
case_ 'driving chain: ask'                              0 "$(edit Edit "$W/src/av_perception_cpp/src/lane_node.cpp" new_string 'x')" guard-edit '"permissionDecision": "ask"'
case_ 'hand-build target: ask'                          0 "$(edit Write "$W/src/av_overtake_cpp/src/overtake_manager.cpp" content 'x')" guard-edit '"permissionDecision": "ask"'
case_ 'ordinary source file: silent'                    0 "$(edit Edit "$W/src/pkg/src/a.cpp" new_string 'x')" guard-edit '^$'

# ---------------------------------------------------------------- guard-bash
case_ 'headless rendering refused'                      2 "$(bash_ Bash 'ign gazebo --headless-rendering x.sdf')" guard-bash
case_ 'buffered echo in a pipe refused'                 2 "$(bash_ Bash 'timeout 10 ros2 topic echo /odom_truth --field pose.pose.position.x | head')" guard-bash
case_ 'unbuffered echo allowed'                         0 "$(bash_ Bash 'PYTHONUNBUFFERED=1 timeout -s INT 10 ros2 topic echo /odom_truth | head')" guard-bash '^$'
case_ 'heredoc through wsl.exe refused'                 2 "$(bash_ Bash 'MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu-22.04 -- bash -lc "python3 - <<EOF
print(1)
EOF"')" guard-bash 'heredoc'
case_ 'substitution next to wsl bash -c refused'        2 "$(bash_ Bash 'MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu-22.04 -- bash -lc "echo $(date)"')" guard-bash 'script file'
case_ 'script file form allowed'                        0 "$(bash_ Bash 'MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu-22.04 -- bash /home/kefan/x_work/x.sh < /dev/null')" guard-bash '^$'
case_ 'posix path without MSYS_NO_PATHCONV refused'     2 "$(bash_ Bash 'wsl.exe -d Ubuntu-22.04 --exec python3 /home/kefan/vlm_av_ws/x.py')" guard-bash 'MSYS_NO_PATHCONV'
case_ 'same command from PowerShell allowed'            0 "$(bash_ PowerShell 'wsl.exe -d Ubuntu-22.04 --exec python3 /home/kefan/vlm_av_ws/x.py')" guard-bash '^$'
case_ 'wsl.exe with only a redirect path allowed'       0 "$(bash_ Bash 'wsl.exe -d Ubuntu-22.04 -- ls < /dev/null')" guard-bash '^$'
case_ 'git commit: ask'                                 0 "$(bash_ Bash 'git commit -m "fix the lint"')" guard-bash '"permissionDecision": "ask"'
case_ 'git -C path push: ask'                           0 "$(bash_ PowerShell 'git -C . push origin master')" guard-bash '"permissionDecision": "ask"'
case_ 'git reset --hard: ask'                           0 "$(bash_ Bash 'git reset --hard HEAD~1')" guard-bash '"permissionDecision": "ask"'
case_ 'commit with a co-author trailer refused'         2 "$(bash_ Bash 'git commit -m "x

Co-Authored-By: Someone <a@b.c>"')" guard-bash 'co-author'
case_ 'read-only git is silent'                         0 "$(bash_ Bash 'git log --oneline -5 && git status --short && git diff --stat')" guard-bash '^$'
case_ 'git show of a commit named push-fix is silent'   0 "$(bash_ Bash 'git log --grep=commit --oneline')" guard-bash '^$'

# ---------------------------------------------------------------- guard-bash: one simulator at a time
case_ 'no simulator: a batch may start'                 0 "$(bash_ Bash 'scripts/run_scenario_batch.sh rows.txt > batch.log 2>&1')" guard-bash '^$'
( exec 9>"$VLM_AV_SIM_LOCK"; flock 9; exec sleep 30 ) & HOLD=$!   # exec: the lock dies with $HOLD
for _ in $(seq 1 50); do flock -n "$VLM_AV_SIM_LOCK" true 2>/dev/null || break; sleep 0.1; done
echo "$HOLD" > "$VLM_AV_SIM_LOCK.pid"
case_ 'lock held: a second batch is refused'            2 "$(bash_ Bash 'scripts/run_scenario_batch.sh rows.txt > batch.log 2>&1')" guard-bash "SIM BUSY: another simulator run holds .* \\(pid $HOLD\\)"
case_ 'lock held: a direct gz sim is refused'           2 "$(bash_ Bash 'gz sim -r world.sdf')" guard-bash 'SIM BUSY'
case_ 'lock held: ign gazebo is refused'                2 "$(bash_ Bash 'nohup ign gazebo -s -r world.sdf &')" guard-bash 'SIM BUSY'
case_ 'lock held: a direct runner is refused'           2 "$(bash_ Bash 'AEB_SENSOR=lidar timeout -s INT 600 ./scripts/run_aeb_scenario.sh inlane 3.0')" guard-bash 'SIM BUSY'
case_ 'lock held: a launch inside bash -c is refused'   2 "$(bash_ Bash 'bash -lc "ros2 launch robot_bringup av_stack.launch.py rviz:=false"')" guard-bash 'SIM BUSY'
case_ 'lock held: a dry run is allowed'                 0 "$(bash_ Bash 'scripts/run_scenario_batch.sh --dry-run rows.txt')" guard-bash '^$'
case_ 'lock held: naming gz sim in a grep is allowed'   0 "$(bash_ Bash "grep -n 'gz sim' scripts/*.sh; pgrep -af 'ign gazebo|gz sim'")" guard-bash '^$'
case_ 'lock held: gz sim inside python -c JSON allowed' 0 "$(bash_ Bash "python3 -c 'import json; print(json.dumps({\"command\": \"gz sim -r w.sdf\"}))' | python3 hook.py guard-bash")" guard-bash '^$'
case_ 'lock held: a quoted runner path is refused'      2 "$(bash_ Bash '"$WS/scripts/run_scenario_batch.sh" rows.txt')" guard-bash 'SIM BUSY'
case_ 'lock held: listing leftovers is allowed'         0 "$(bash_ Bash 'bash scripts/stop_av_stack.sh -n')" guard-bash '^$'
echo 999999 > "$VLM_AV_SIM_LOCK.pid"
case_ 'lock held by a leftover of an ended run'         2 "$(bash_ Bash 'gz sim -r world.sdf')" guard-bash 'SIM BUSY: a leftover of an ended run \(pid 999999\)'
kill $HOLD 2>/dev/null; wait $HOLD 2>/dev/null
( exec -a "hooktest_gz_$$ gazebo -s -r world.sdf" sleep 30 ) & GZ=$!; sleep 0.3
case_ 'gazebo running, no lock: av_stack launch refused' 2 "$(bash_ Bash 'ros2 launch robot_bringup av_stack.launch.py aeb:=false')" guard-bash 'SIM BUSY: a simulator is running'
kill $GZ 2>/dev/null; wait $GZ 2>/dev/null
case_ 'all gone: the batch may start again'             0 "$(bash_ Bash 'scripts/run_scenario_batch.sh rows.txt')" guard-bash '^$'

# the lock itself (sim_lock in the real scripts/_av_stack_common.sh)
COMMON="$REAL_WS/scripts/_av_stack_common.sh"
bash -c 'source "$1"; sim_lock; exec sleep 30' _ "$COMMON" & HOLD=$!
for _ in $(seq 1 50); do [ "$(cat "$VLM_AV_SIM_LOCK.pid" 2>/dev/null)" = "$HOLD" ] && break; sleep 0.1; done
check 'sim_lock writes the holder pid'                  test "$(cat "$VLM_AV_SIM_LOCK.pid")" = "$HOLD"
out=$(bash -c 'source "$1"; sim_lock; echo started' _ "$COMMON" 2>&1); rc=$?
check 'sim_lock: a second run exits 75'                 test "$rc" = 75
check 'sim_lock: it says SIM BUSY with the holder pid'  grep -q "SIM BUSY: another simulator run holds .* (pid $HOLD)" <<<"$out"
check 'sim_lock: the second run started nothing'        bash -c '! grep -q started <<<"$1"' _ "$out"
kill $HOLD 2>/dev/null; wait $HOLD 2>/dev/null
bash -c 'source "$1"; sim_lock; sleep 30 & echo $! > "$2"' _ "$COMMON" "$T/orphan.pid"
out=$(bash -c 'source "$1"; sim_lock' _ "$COMMON" 2>&1); rc=$?
check 'sim_lock: a leftover child keeps the lock (75)'  test "$rc" = 75
check 'sim_lock: it names the ended run'                grep -q 'SIM BUSY: a leftover of an ended run' <<<"$out"
kill "$(cat "$T/orphan.pid")" 2>/dev/null; sleep 0.2
out=$(bash -c 'source "$1"; sim_lock; bash -c "source \"\$1\"; sim_lock && echo nested-ok" _ "$1"' _ "$COMMON" 2>&1); rc=$?
check 'sim_lock: a runner inside the batch keeps its lock' test "$rc" = 0 -a "$out" = nested-ok
out=$(bash -c 'source "$1"; sim_lock && echo free-ok' _ "$COMMON" 2>&1)
check 'sim_lock: free again once the holder exits'      test "$out" = free-ok
lock_first() {  # every simulator script calls sim_lock before its first cleanup or launch
    local f
    for f in run_scenario_batch run_headless_lap run_aeb_scenario run_acc_scenario run_overtake_scenario probe_obstacle_range; do
        awk '/^sim_lock( |$)/ {print "ok"; exit} /^[[:space:]]*(av_cleanup|cleanup|av_launch|"\$\{CMD\[@\]\}"|ros2 launch)( |$)/ {exit}' \
            "$REAL_WS/scripts/$f.sh" | grep -q ok || { echo "$f.sh: no sim_lock before its first cleanup"; return 1; }
    done
}
check 'every simulator script locks before its cleanup' lock_first

# ---------------------------------------------------------------- the Linux route (Claude Code inside WSL)
L="$VLM_AV_WS"   # how a path arrives from a session inside WSL
CLAUDE_HOST=linux case_ 'linux: generated page denied'      2 "$(edit Edit "$L/local/kb/architecture.html" new_string 'x')" guard-edit 'generated page'
CLAUDE_HOST=linux case_ 'linux: aeb_node.cpp asks'          0 "$(edit Edit "$L/src/av_safety_cpp/src/aeb_node.cpp" new_string 'x')" guard-edit '"permissionDecision": "ask"'
CLAUDE_HOST=linux case_ 'linux: relative path is resolved'  2 "$(edit Edit "local/kb/source_guide.html" new_string 'x')" guard-edit 'generated page'
printf '# new note\n\nline %s here\n' "$EM" > local/notes/linux_new.md
CLAUDE_HOST=linux case_ 'linux: em dash in a new note'      2 "$(edit Write "$L/local/notes/linux_new.md" content "line $EM here")" post-edit 'em dash'
rm local/notes/linux_new.md
CLAUDE_HOST=linux case_ 'linux: plain bash -c with $( )'    0 "$(bash_ Bash 'bash -c "echo $(date)"')" guard-bash '^$'
CLAUDE_HOST=linux case_ 'linux: heredoc allowed'            0 "$(bash_ Bash 'python3 - <<EOF
print(1)
EOF')" guard-bash '^$'
CLAUDE_HOST=linux case_ 'linux: heredoc that mentions wsl.exe allowed' 0 "$(bash_ Bash 'cat >> notes.md <<EOF
the wsl.exe route stays as a fallback
EOF')" guard-bash '^$'
CLAUDE_HOST=linux case_ 'linux: grep for wsl.exe /path allowed' 0 "$(bash_ Bash 'grep -rn wsl.exe /home/kefan/vlm_av_ws/.claude')" guard-bash '^$'
CLAUDE_HOST=linux case_ 'linux: headless rendering refused' 2 "$(bash_ Bash 'ign gazebo --headless-rendering x.sdf')" guard-bash 'headless'

# ---------------------------------------------------------------- session-start
git add -A; git commit -qm 'tests so far'
out=$(echo '{"session_id":"s1","source":"startup"}' | python3 "$HOOK" session-start)
check 'session start prints the overtake row'           grep -q 'O1 truck overtake' <<<"$out"
check 'session start prints the first track row'        grep -q 'L0 spike' <<<"$out"
check 'session start does not print a later table'      bash -c '! grep -q "not | status" <<<"$1"' _ "$out"
check 'session start prints the WSL rules'              grep -q 'MSYS_NO_PATHCONV=1' <<<"$out"
out_l=$(echo '{"session_id":"sl","source":"startup"}' | CLAUDE_HOST=linux python3 "$HOOK" session-start)
check 'linux session start prints the Linux rules'      grep -q 'Linux session inside WSL' <<<"$out_l"
check 'linux session start has no MSYS_NO_PATHCONV'     bash -c '! grep -q "MSYS_NO_PATHCONV" <<<"$1"' _ "$out_l"
check 'session stamp written'                           test -s "$VLM_AV_HOOK_TMP/claude_session_s1.json"
check 'first run starts the sync marker at HEAD'        test "$(cat .git/kb_synced_head)" = "$(git rev-parse HEAD)"
before=$(cat "$VLM_AV_HOOK_TMP/claude_session_s1.json")
echo '{"session_id":"s1","source":"compact"}' | python3 "$HOOK" session-start >/dev/null
check 'a compact restart keeps the session stamp'       test "$before" = "$(cat "$VLM_AV_HOOK_TMP/claude_session_s1.json")"

# sync marker: hand commits since the last sync
echo 'int d;' >> src/pkg/src/a.cpp; echo "// note $EM here" >> src/pkg/src/a.cpp
git commit -qam 'hand commit touching code'
out=$(echo '{"session_id":"s2"}' | python3 "$HOOK" session-start)
check 'a code commit since the sync is listed'          grep -q 'SYNC NEEDED: 1 commit' <<<"$out"
check 'the hand commit is linted'                       grep -q 'em dash (src/pkg/src/a.cpp' <<<"$out"
python3 "$HOOK" mark-synced </dev/null >/dev/null
out=$(echo '{"session_id":"s3"}' | python3 "$HOOK" session-start)
check 'mark-synced silences it'                         bash -c '! grep -q "SYNC NEEDED" <<<"$1"' _ "$out"
echo 'doc' > README.md; git add -A; git commit -qm 'docs only'
out=$(echo '{"session_id":"s4"}' | python3 "$HOOK" session-start)
check 'a commit without code moves the marker silently' bash -c '! grep -q "SYNC NEEDED" <<<"$1" && test "$(cat .git/kb_synced_head)" = "$(git rev-parse HEAD)"' _ "$out"
git commit -q --allow-empty -m tmp; git rev-parse HEAD > .git/kb_synced_head; git reset -q --hard HEAD~1
echo 'int e;' >> src/pkg/src/a.cpp; git commit -qam 'after rewrite'
out=$(echo '{"session_id":"s5"}' | python3 "$HOOK" session-start)
check 'a rewritten history asks for a diff-based sync'  grep -q 'no longer an ancestor' <<<"$out"
python3 "$HOOK" mark-synced </dev/null >/dev/null
sed -i "s/ $EM here/ here/" src/pkg/src/a.cpp; git commit -qam 'plain dash'

# ---------------------------------------------------------------- stop-check without a session stamp (old sessions)
echo 'int f;' >> src/pkg/src/a.cpp
touch -d '3 hours ago' local/notes/*.md
case_ 'no stamp: code changed, notes 3 h old'           2 '{"session_id":"n1"}' stop-check 'sync-knowledge-base'
case_ 'no stamp: fires once per session'                0 '{"session_id":"n1"}' stop-check
touch local/notes/lidar_implementation.md
case_ 'no stamp: note touched'                          0 '{"session_id":"n2"}' stop-check
git checkout -q src/pkg/src/a.cpp; touch -d '3 hours ago' local/notes/*.md
case_ 'no stamp: no code change'                        0 '{"session_id":"n3"}' stop-check

# ---------------------------------------------------------------- stop-check with a session stamp
stamp() { printf '{"start": %s, "pids": []}' "$(date -d "$2" +%s)" > "$VLM_AV_HOOK_TMP/claude_session_$1.json"; }
stamp k1 '10 minutes ago'
mkdir -p src/newpkg/src; echo 'int g;' > src/newpkg/src/g.cpp
touch -d '30 minutes ago' local/notes/*.md
case_ 'new untracked package, note older than session'  2 '{"session_id":"k1"}' stop-check 'src/newpkg/src/g.cpp'
stamp k2 '10 minutes ago'; touch local/notes/lidar_implementation.md
case_ 'note written since the session began'            0 '{"session_id":"k2"}' stop-check
stamp k3 '10 minutes ago'; touch -d '30 minutes ago' local/notes/*.md src/newpkg/src/g.cpp
case_ 'code older than the session is not this session' 0 '{"session_id":"k3"}' stop-check
rm -rf src/newpkg

# sweep: a file written through a shell (never seen by post-edit)
stamp w1 '10 minutes ago'; touch local/notes/lidar_implementation.md
printf '#!/bin/bash\n# a %s b\n' "$EM" > scripts/by_shell.sh
case_ 'sweep reports a shell-written file'              2 '{"session_id":"w1"}' stop-check 'scripts/by_shell.sh'
check 'sweep set the mode of the shell-written script'  test -x scripts/by_shell.sh
case_ 'sweep reports once per session'                  0 '{"session_id":"w1"}' stop-check
rm scripts/by_shell.sh

# build freshness
stamp b1 '10 minutes ago'; touch local/notes/lidar_implementation.md
touch -d '5 minutes ago' build/pkg/colcon_build.rc; echo 'int h;' >> src/pkg/src/a.cpp
case_ 'C++ newer than the last build'                   2 '{"session_id":"b1"}' stop-check 'packages-select pkg'
touch build/pkg/colcon_build.rc
stamp b2 '10 minutes ago'
case_ 'built after the change'                          0 '{"session_id":"b2"}' stop-check
git checkout -q src/pkg/src/a.cpp

# leftover simulator processes
stamp p1 '10 minutes ago'
( exec -a "$VLM_AV_SIM_PROCS ign gazebo server" sleep 30 ) &
SIM=$!; sleep 0.3
case_ 'a simulator started in this session is reported' 2 '{"session_id":"p1"}' stop-check 'stop_av_stack.sh'
case_ 'reported once for the same processes'            0 '{"session_id":"p1"}' stop-check
stamp p2 '10 minutes ago'
case_ 'not reported while a background task runs'       0 '{"session_id":"p2","background_tasks":[{"id":"x"}]}' stop-check
case_ 'subagent stop reports it too'                    2 '{"session_id":"p2"}' subagent-stop 'subagent-stop'
printf '{"start": 0, "pids": ["%s"]}' "$(pgrep -f "$VLM_AV_SIM_PROCS" | head -1)" > "$VLM_AV_HOOK_TMP/claude_session_p3.json"
case_ 'a process that predates the session is ignored'  0 '{"session_id":"p3"}' subagent-stop
kill $SIM 2>/dev/null; wait $SIM 2>/dev/null

# change record (agent_changes.py): what the VS Code source guide highlights
mkdir -p src/chg && printf 'a\nb\nc\nd\n' > src/chg/x.cpp && printf 'one\n' > src/chg/y.py && git add src/chg && git commit -qm chg
echo 'user' >> src/chg/y.py                     # dirty before the session: not Claude's
LATEST=$(git rev-parse --absolute-git-dir)/claude_changes/latest.json
jq_() { python3 -c "import json,sys; d=json.load(open('$LATEST')); sys.exit(0 if ($1) else 1)"; }
case_ 'session start takes the change snapshot'         0 '{"session_id":"c1","source":"startup"}' session-start
sleep 1
case_ 'turn start takes the change snapshot'            0 '{"session_id":"c1"}' turn-start '^$'
sleep 0.05
printf 'a\nB\nc\n' > src/chg/x.cpp; echo 'claude' >> src/chg/y.py; printf 'n\n' > src/chg/z.sh
git add src/chg/z.sh && git commit -qm mid      # committed during the turn: still the turn's change
echo '{"session_id":"c1"}' | python3 "$HOOK" stop-check >/dev/null 2>&1
check 'stop writes the change record'                   test -f "$LATEST"
check 'record: a replaced line and a removed one'       jq_ "[(h['k'],h['a'],h['b']) for F in d['turn']['files'] if F['f']=='src/chg/x.cpp' for h in F['hunks']]==[('mod',2,2),('del',3,3)]"
check 'record: the user line before the session is not counted' jq_ "[(h['k'],h['a']) for F in d['session']['files'] if F['f']=='src/chg/y.py' for h in F['hunks']]==[('add',3)]"
check 'record: a file committed mid-turn still counts'  jq_ "any(F['f']=='src/chg/z.sh' and F['new_file'] for F in d['turn']['files'])"
check 'record: the base for the diff view exists'       jq_ "all(open(d['root']+'/'+F['base']).read() is not None for F in d['turn']['files'])"
printf 'note\n' > local/notes/chg.md                                 # gitignored: invisible to git status
case_ 'turn start before an ignored-file edit'          0 '{"session_id":"c1"}' turn-start '^$'
sleep 0.05
case_ 'guard-edit takes the base of an ignored file'    0 "$(edit Edit "$W/local/notes/chg.md" new_string x | sed 's/^{/{"session_id":"c1",/')" guard-edit
case_ 'and notes an ignored file that does not exist'   0 "$(edit Write "$W/local/notes/new.md" content x | sed 's/^{/{"session_id":"c1",/')" guard-edit
printf 'note\nmore\n' > local/notes/chg.md; printf 'n\n' > local/notes/new.md
echo '{"session_id":"c1"}' | python3 "$HOOK" stop-check >/dev/null 2>&1
check 'record: an edited ignored file counts'           jq_ "[(F['f'],[(h['k'],h['a']) for h in F['hunks']]) for F in d['turn']['files'] if F['f']=='local/notes/chg.md']==[('local/notes/chg.md',[('add',2)])]"
check 'record: a new ignored file counts as new'        jq_ "any(F['f']=='local/notes/new.md' and F['new_file'] for F in d['turn']['files'])"
rm -f local/notes/chg.md local/notes/new.md
TURN1=$(python3 -c "import json; print(json.load(open('$LATEST'))['turn']['id'])")
sleep 0.05
case_ 'a second turn starts'                            0 '{"session_id":"c1"}' turn-start '^$'
echo '{"session_id":"c1"}' | python3 "$HOOK" stop-check >/dev/null 2>&1
check 'a turn that changed nothing keeps the last turn' jq_ "d['turn']['id']=='$TURN1'"
# review: approve stages one change, unapprove takes it out, a revert is logged for the next prompt
AC="$(dirname "$HOOK")/agent_changes.py"
printf 'r1\nr2\nr3\nr4\nr5\nr6\nr7\nr8\n' > src/chg/r.cpp && git add src/chg/r.cpp && git commit -qm r
case_ 'review turn starts'                              0 '{"session_id":"c1"}' turn-start
sleep 0.05
printf 'R1\nr2\nr3\nr4\nr5\nr6\nr8\n' > src/chg/r.cpp; printf 'brand\nnew\n' > src/chg/n.cpp
echo '{"session_id":"c1"}' | python3 "$HOOK" stop-check >/dev/null 2>&1
hid() { python3 -c "import json; d=json.load(open('$LATEST')); print([h['id'] for F in d['turn']['files'] if F['f']=='$1' for h in F['hunks']][$2])"; }
M1=$(hid src/chg/r.cpp 0); D1=$(hid src/chg/r.cpp 1); N1=$(hid src/chg/n.cpp 0)
check 'approve stages only that change'                 bash -c "echo '{\"file\":\"src/chg/r.cpp\",\"ids\":[\"$M1\"]}' | python3 '$AC' approve | grep -q '\"staged\": \[\"$M1\"\]' && git diff --cached | grep -q '^+R1' && ! git diff --cached | grep -q '^-r7'"
check 'the record marks it approved'                    jq_ "[h.get('approved') for F in d['turn']['files'] if F['f']=='src/chg/r.cpp' for h in F['hunks']]==[True,None]"
check 'a removed range can be approved too'             bash -c "echo '{\"file\":\"src/chg/r.cpp\",\"ids\":[\"$D1\"]}' | python3 '$AC' approve >/dev/null && git diff --cached | grep -q '^-r7'"
check 'unapprove unstages it again'                     bash -c "echo '{\"file\":\"src/chg/r.cpp\",\"ids\":[\"$M1\",\"$D1\"]}' | python3 '$AC' unapprove >/dev/null && [ -z \"\$(git diff --cached)\" ]"
check 'approving a new file adds it'                    bash -c "echo '{\"file\":\"src/chg/n.cpp\",\"ids\":[\"$N1\"]}' | python3 '$AC' approve >/dev/null && git diff --cached --name-only | grep -qx src/chg/n.cpp"
check 'unapproving it takes it out of the index'        bash -c "echo '{\"file\":\"src/chg/n.cpp\",\"ids\":[\"$N1\"]}' | python3 '$AC' unapprove >/dev/null && [ -z \"\$(git diff --cached)\" ] && [ -f src/chg/n.cpp ]"
HD=$(python3 -c "import json; d=json.load(open('$LATEST')); print(json.dumps([h for F in d['turn']['files'] if F['f']=='src/chg/r.cpp' for h in F['hunks']][1]))")
printf 'R1\nr2\nr3\nr4\nr5\nr6\nr7\nr8\n' > src/chg/r.cpp   # what the editor's revert writes
check 'a logged revert leaves the other change'         bash -c "echo '{\"file\":\"src/chg/r.cpp\",\"hunks\":[$HD],\"notes\":{\"$D1\":\"f()\"}}' | python3 '$AC' reverted >/dev/null"
check 'the record drops the reverted change'            jq_ "[h['k'] for F in d['turn']['files'] if F['f']=='src/chg/r.cpp' for h in F['hunks']]==['mod']"
case_ 'the next prompt tells Claude about the review'   0 '{"session_id":"c1"}' turn-start 'reverted src/chg/r.cpp after L6 \(f\(\)\)'
case_ 'and only once'                                   0 '{"session_id":"c1"}' turn-start '^$'
check 'a path outside the repo is refused'              bash -c "echo '{\"file\":\"../x\",\"ids\":[]}' | python3 '$AC' approve | grep -q error"
# source-guide notes (guide_notes.py): threads, the ask prompt, change requests through the hooks
GN="$(dirname "$HOOK")/guide_notes.py"
gn() { printf '%s' "$2" | python3 "$GN" "$1"; }
nq() { python3 -c "import json,sys; d=json.load(open('$(git rev-parse --absolute-git-dir)/source_guide_notes/threads.json')); sys.exit(0 if ($1) else 1)"; }
A='{"items":[{"t":"block","id":"src/chg/r.cpp:1","name":"f","f":"src/chg/r.cpp","l":1,"e":3,"label":"f"}],"path":["System"],"setup":"all"}'
check 'a question thread is added'                      bash -c "gn() { printf '%s' \"\$2\" | python3 '$GN' \"\$1\"; }; gn add '{\"kind\":\"ask\",\"anchor\":$A,\"text\":\"what is R1?\"}' | grep -q '\"id\": 1'"
check 'its prompt quotes the anchored lines'            bash -c "printf '{\"id\":1}' | python3 '$GN' ask-prompt | grep -q 'R1' "
check 'a reply marks it done'                           bash -c "python3 '$GN' reply 1 'R1 is the first line' | grep -q replied"
check 'the thread has the reply and the done mark'      nq "d['threads'][0]['msgs'][-1]['who']=='claude' and 'done' in d['threads'][0]['marks']"
check 'a thread without text is refused'                bash -c "printf '{\"kind\":\"ask\",\"text\":\" \"}' | python3 '$GN' add | grep -q error"
case_ 'the session meets the note store'                0 '{"session_id":"g1","prompt":"hello"}' turn-start
gn add "{\"kind\":\"modify\",\"anchor\":$A,\"text\":\"rename R1\"}" >/dev/null
REQ=$(printf '{"id":2}' | python3 "$GN" request | python3 -c "import json,sys; print(json.load(sys.stdin)['request'])")
check 'a change request writes its file'                bash -c "grep -q 'rename R1' '$REQ' && grep -q 'guide_notes.py reply 2' '$REQ'"
gn add "{\"kind\":\"comment\",\"anchor\":$A,\"text\":\"looks odd\"}" >/dev/null
case_ 'the prompt naming it marks it seen, lists the comment' 0 "{\"session_id\":\"g1\",\"prompt\":\"Do the source-guide request in $REQ\"}" turn-start 'looks odd'
check 'the request is seen and bound to the session'    nq "d['threads'][1]['sid']=='g1' and 'seen' in d['threads'][1]['marks']"
sleep 0.05; echo 'R9' >> src/chg/r.cpp
case_ 'stop asks for the reply'                         2 '{"session_id":"g1"}' stop-check 'request 2 has no reply'
check 'and marks it working'                            nq "'working' in d['threads'][1]['marks']"
case_ 'the reply reminder comes once'                   0 '{"session_id":"g1"}' stop-check
case_ 'a comment is listed only once'                   0 '{"session_id":"g1","prompt":"next"}' turn-start '^$'
check 'a read-only question run skips every hook'       bash -c "echo '{\"session_id\":\"g2\",\"prompt\":\"x\"}' | CLAUDE_GUIDE_ASK=1 python3 '$HOOK' turn-start; [ ! -f \"\$(git rev-parse --absolute-git-dir)/claude_changes/g2/turn.json\" ]"
git checkout -q src/chg/r.cpp 2>/dev/null || true
git rm -rqf src/chg && git commit -qm rm-chg

# ---------------------------------------------------------------- token usage (usage.py)
USAGE="$(dirname "$HOOK")/usage.py"
U="$T/usage"; mkdir -p "$U/s1/subagents"
asst() {  # asst ID TIME IN CACHE_READ OUT [SIDECHAIN]
    printf '{"type":"assistant","timestamp":"2026-12-01T10:%s:00Z","isSidechain":%s,"message":{"id":"%s","usage":{"input_tokens":%s,"cache_creation_input_tokens":0,"cache_read_input_tokens":%s,"output_tokens":%s}}}\n' "$2" "${6:-false}" "$1" "$3" "$4" "$5"
}
user() { printf '{"type":"user","uuid":"%s","timestamp":"2026-12-01T10:%s:00Z","message":{"content":%s}}\n' "$1" "$2" "$3"; }
{
    user p1 00 '"first task"'
    asst m1 01 10 1000 5; asst m1 01 10 1000 5    # one call, logged once per content block
    user r1 02 '[{"type":"tool_result","content":"x"}]'
    asst m2 03 20 2000 7
    user c1 04 '"<command-name>/context</command-name>"'
    user c2 04 '"<local-command-stdout>ctx</local-command-stdout>"'
    user p2 05 '"second task"'
    asst m3 06 30 3000 9
} > "$U/s1.jsonl"
asst a1 07 100 0 50 true > "$U/s1/subagents/agent-x.jsonl"
asst a0 01 999 0 999 true >> "$U/s1/subagents/agent-x.jsonl"
check 'usage: calls once per message id, local commands start no task, agents by time' python3 -c "
import sys; sys.path.insert(0, '$(dirname "$HOOK")'); import usage
t = usage.tasks('$U/s1.jsonl')
assert [x['prompt'] for x in t] == ['first task', 'second task'], t
assert t[0]['main']['calls'] == 2 and t[0]['main']['cache_read_input_tokens'] == 3000 and t[0]['main']['output_tokens'] == 12, t[0]
assert t[1]['main']['calls'] == 1 and t[1]['ctx'] == 3030, t[1]
assert t[0]['sub']['input_tokens'] == 999 and t[1]['sub']['input_tokens'] == 100, t"
check 'usage: the status line shows context, task, cost, plan limits, cache' bash -c "echo '{\"transcript_path\":\"$U/s1.jsonl\",\"context_window\":{\"context_window_size\":1000000,\"used_percentage\":2},\"cost\":{\"total_cost_usd\":0.5},\"rate_limits\":{\"five_hour\":{\"used_percentage\":2,\"resets_at\":4102444800},\"seven_day\":{\"used_percentage\":16}},\"prompt_cache\":{\"warm\":true,\"expires_at\":4102444800}}' | python3 '$USAGE' statusline | grep -qE 'ctx 3.0k \(2% used\) \| task 1 calls, in 3.0k \(99% cached\), out 9, agents 1 calls 150 \| session 2 tasks.*\\\$0\.50 \| plan 5h 2% \(resets [0-9:]+\), 7d 16% \| cache warm [0-9]+m'"
check 'usage: the Stop hook records the session'        bash -c "echo '{\"session_id\":\"s1\",\"transcript_path\":\"$U/s1.jsonl\"}' | python3 '$HOOK' stop-check >/dev/null 2>&1; grep -q 'second task' \"\$(git rev-parse --absolute-git-dir)/claude_usage/sessions/s1.json\""
check 'usage: the report reads a recorded session'      bash -c "CLAUDE_CONFIG_DIR='$U/none' python3 '$USAGE' report | grep -q '2 tasks: 5 calls'"

# ---------------------------------------------------------------- the real workspace (read-only)
check 'hook.py compiles'                                python3 -m py_compile "$HOOK"
check 'protected_paths.yaml parses with rules'          python3 -c "import yaml,sys; r=yaml.safe_load(open('$REAL_WS/.claude/hooks/protected_paths.yaml'))['rules']; sys.exit(0 if len(r) >= 5 and all(x['action'] in ('deny','ask') and x['paths'] and x['reason'] for x in r) else 1)"
check 'settings.json registers every entry point'       python3 -c "
import json,sys
s=open('$REAL_WS/.claude/settings.json').read(); json.loads(s)
sys.exit(0 if all(e in s for e in ('post-edit','guard-edit','guard-bash','session-start','stop-check','subagent-stop','turn-start')) else 1)"
check 'settings.json gives every hook a Linux route'    python3 -c "
import json,sys
cmds=[h['command'] for gs in json.load(open('$REAL_WS/.claude/settings.json'))['hooks'].values() for g in gs for h in g['hooks']]
sys.exit(0 if cmds and all(c.startswith('case \"\$(uname -s)\" in Linux)') and 'CLAUDE_HOST=linux' in c for c in cmds) else 1)"

echo "$pass passed, $fail failed"
[ "$fail" = 0 ]
