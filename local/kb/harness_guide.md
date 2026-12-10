# vlm_av_ws AI Harness Guide

Written 2026-11-29.
The editable copy is the Claude Doc https://claude.ai/artifact/6ZjCbeciAmNqQ4jpRtgKX1; this file is a snapshot of it.

The harness makes Claude Code launch, validate and document this ROS 2 driving stack the same way every time, by pushing each lesson into the strongest layer that can hold it: a script, a hook, a check, a skill, an agent, an eval or a memory.

## At a glance

```text
hooks (.claude/hooks/hook.py, run inside WSL like Claude Code itself) wrap every session event and tool call:
  SessionStart -> session-start   status rows, leftovers, unsynced commits
  PreToolUse   -> guard-bash, guard-edit
  PostToolUse  -> post-edit
  Stop         -> stop-check      rebuild pages, lint, build and sync reminders
  SubagentStop -> subagent-stop

  inside them, the session:
    loads   CLAUDE.md files (12) and skills (16, on a matching request)
    sends   long jobs to agents (6, read-only, Sonnet)
    runs    the simulator only through scripts (scripts/, tools/avkit/)
    reads   and writes the knowledge base (local/kb/, local/notes/, local/plans/, docs/reports/)

  proof: check_harness.sh, hook tests, seeded faults, ref_lint, golden, graph_check, evals
```

Hooks wrap every session event and tool call; inside them, the session loads instructions and skills, hands long jobs to read-only agents, and reaches the simulator only through scripts.
The knowledge base and every check are tested against the code.

| Layer, strongest first | Use it when | Example in this repo |
| --- | --- | --- |
| Script | the failure can be removed by doing the job one fixed way | `run_scenario_batch.sh`, `ros_probe.py` |
| Hook | a known mistake can be recognised mechanically | `guard-bash` refuses `--headless-rendering` |
| Check | a document's claim can be compared with the code | each skill's `check.sh`, `ref_lint.py`, `kb_index.py --check` |
| Skill / CLAUDE.md | the job needs judgement and steps | `run-scenario`, `src/av_safety_cpp/CLAUDE.md` |
| Agent | the job is long and would fill the main context | `scenario-runner`, `sim-debugger` |
| Eval | a behaviour must be measured over time | `local/harness/evals/evals.yaml` |
| Memory | a preference of yours, with the reason | "lidar runs use the short track" |

When a rule in a weaker layer keeps being ignored, it moves up a layer: a CLAUDE.md line that failed twice becomes a hook.

## Instructions: the CLAUDE.md files

Twelve CLAUDE.md files hold the rules that need judgement: one at the root and one in each directory with its own traps.
Claude Code loads the root file at session start and a directory's file the first time it works in that directory.

**Root `CLAUDE.md`** holds only what is permanent: what the project is, how to build and run it, the four setups (vlm, aeb, lidar, acc), the invariants that span packages, the WSL2 + Gazebo quirks, and where everything else lives.
Status never goes here; it lives in the status tables of the two notes, so this file does not go stale.

| Directory file | What it guards |
| --- | --- |
| `src/av_perception_cpp/` | derived intrinsics, duplicated camera extrinsics, `img_access.hpp`, the depth-driven tick, paint colour gates |
| `src/av_behavior_cpp/src/mpc/` | run the offline `mpc_closed_loop_sim` before any Gazebo lap; baselines; hold and path-end rules |
| `src/av_safety_cpp/` | AEB fixes A-F (never paste plan code over `aeb_node`), the three sensor-dependent places, lidar extrinsics |
| `src/robot_bringup/` | the single owner of `map_origin_*`, per-setup RViz copies, the lidar bridge, the `acc` launch guard |
| `src/av_control_cpp/` | the arbiter's priority order; a missing safety channel is a fault |
| `src/av_planning_coordinator/` | velocity only, event-driven, required topics hold the car |
| `src/av_features_cpp/` | ACC only caps speed, the false-lead gate, the 13-field state layout |
| `src/av_overtake_cpp/` | the single path owner, publish from the lane callback, world-stable offset |
| `src/vlm_planner_py/` | venv rules, raw numpy decode, the VLM only caps speed |
| `scripts/`, `tools/avkit/` | one stack lifecycle (`_av_stack_common.sh`), recorder and analyzer conventions, no pandas, exec bits |

**Example.** You ask Claude to add a stop-line feature.
Before it touches `src/av_planning_coordinator/`, that directory's CLAUDE.md loads and tells it a feature reaches the car only as a `VelocityConstraint` added by configuration, never by editing the coordinator's code.

The global `~/.claude/CLAUDE.md` adds the cross-project rules (no em dash, no agent co-author, never hand-edit a CHANGELOG, reproduce a bug end to end first).
Every rule from all these files is also registered in `local/kb/invariants.yaml` (see Knowledge base), so a rule's owner, its restatements and its enforcer are known.

## Skills: 16 playbooks

A skill is a procedure Claude loads only when a request matches it, so the steps for a scenario run or a knowledge-base sync are the same every time without filling every session's context.

**What a skill is made of.** Each lives in `.claude/skills/<name>/` and has two files:

- `SKILL.md`: YAML frontmatter with `name` and a `description` listing the phrases that trigger it ("run the inlane row", "why did the car stop"), then the steps, the commands, and what to check in the output.
- `check.sh`: asserts every claim the skill makes against the code, using helpers from `.claude/skills/check_lib.sh` (`skill_says`, `need_grep`, `same_set`, `case_labels`).
  For example, `run-scenario/check.sh` checks that the AEB rows the skill lists are exactly the `case` labels in `scripts/run_aeb_scenario.sh`, and that the `INVALID RUN` and `stack never came up healthy` lines it tells you to look for still exist in `_av_stack_common.sh`.

When `check_harness.sh` runs and a skill's check passes, the skill's description gets today's "Last verified" date.
A skill whose code moved on fails its check instead of silently giving wrong advice.

**How it is used.** You do not name skills; you ask in your own words and Claude Code matches the description.
You can also type `/<skill-name>` to invoke one directly, with arguments where the skill takes them (`/run-scenario aeb inlane 2.0 lidar`).

### Run and validate

| Skill | What it does | Example request |
| --- | --- | --- |
| `run-av-stack` | builds the workspace and launches any of the four setups, headless or with the terminator demo | "start the acc demo" |
| `run-scenario` | runs one AEB or ACC row: resolves row, speed and sensor, checks for leftovers, runs the script, validates the log, compares the metrics with the reference row in `docs/reports/` | "run the lidar inlane row at 2 m/s" |
| `validate-av-lap` | records a headless lap, analyzes it, compares `metrics.json` with `docs/baselines/` and reads the plots | "did my MPC change break lane following?" |
| `demo-check` | launches a demo mode and checks every terminator pane and RViz display | "check the overtake demo still works" |
| `wsl-ros-ops` | the operating rules for the WSL workspace: `PYTHONUNBUFFERED=1 timeout -s INT` for piped echo, background runs with a log, stopping leftovers, the environment; a legacy section for a Windows-side session | loaded whenever Claude runs ROS, colcon, Gazebo or a script |

### Build from plans

| Skill | What it does | Example request |
| --- | --- | --- |
| `write-plan-step` | writes a build tutorial with full code under `local/plans/` for you to build by hand; it never touches the repo's code | "write the plan for overtake task 4" |
| `execute-plan-step` | builds one plan task, runs its Check, and accepts it the way this project does (plan-reviewer first) | "do task 5 of L5" |
| `check-hand-build` | reviews code you built by hand against the plan and the rules (via invariant-reviewer), runs the task's Check, writes the knowledge base back; never edits your code | "check what I built for overtake task 3" |
| `add-av-feature` | adds a perception, safety or behaviour feature as a new package wired by launch remapping, with the class table of where each kind of feature plugs in | "add a traffic-light stop feature" |
| `check-param-sync` | keeps values duplicated by hand (camera and lidar mounts, sedan dimensions) equal across the xacro, the YAML configs, node defaults and analysis tools | "I moved the lidar 10 cm forward" |

### Understand and research

| Skill | What it does | Example request |
| --- | --- | --- |
| `explain-av-code` | walks through a node, file or parameter with the design reasoning and theory from the notes and plans | "how does the coordinator pick the binding constraint?" |
| `debug-sim-run` | evidence-first debugging: reproduce as a recorded run, read the recording, one hypothesis, one change, the same run again; hands long investigations to sim-debugger | "why did AEB brake on this lap?" |
| `feature-scout` | finds candidate ADAS features in outside sources (taxonomies, test protocols, open-source stacks, papers) and ranks them against what the stack can support; never builds | "what should we build next?" |

### Keep it in sync

| Skill | What it does | Example request |
| --- | --- | --- |
| `sync-knowledge-base` | after any code change, writes it back into the notes' status rows, `index.yaml`, decisions, CLAUDE.md files and skills, then marks the sync with `hook.py mark-synced` | "sync the docs", or when the Stop hook asks for it |
| `write-test-report` | turns recorded sessions into a `docs/reports/<name>.md` with the numbers, the plots and the verdict | "write up the ACC runs" |
| `harness-retro` | turns a session's friction (refused commands, retries, corrections) into proposed harness changes: a guard, a skill line, an eval or a memory; applies none without you | "what should the harness learn from this session?" |

**Example: a skill catching its own drift.** If someone renames the `curve` row in `run_aeb_scenario.sh` to `bend`, the next `check_harness.sh` run fails `skill run-scenario` with a `same_set` mismatch, and the skill keeps its old "Last verified" date until it is corrected.

## Agents: 6 read-only workers

An agent is a subagent with its own context window that does one long job and returns one verdict, so simulator logs and multi-file reviews never fill the main conversation.

**What an agent is made of.** Each is one file, `.claude/agents/<name>.md`: frontmatter with `name`, a `description` saying when to use it, `tools` and `model`, then its procedure.
All six:

- run on `model: sonnet`, cheaper than the main session;
- get only `Read, Grep, Glob, Bash`, never Edit or Write, and are told never to change code or parameters;
- carry the WSL operating rules inline, because a subagent does not see the SessionStart output;
- are covered by the `SubagentStop` hook, which reports any simulator process an agent left running.

**How it is used.** Claude starts an agent when a request matches its description, or a skill starts it as one of its steps.
You can also ask for one by name ("use the kb-auditor").

### Run the simulator

| Agent | What it does | Started by | Example |
| --- | --- | --- | --- |
| `scenario-runner` | runs a list of AEB or ACC rows unattended through `scripts/run_scenario_batch.sh`, flags INVALID runs, re-analyzes every session with the current analyzer, returns the comparison table | a request for more than one row | "run all five ACC rows" |
| `regression-checker` | records one headless lap per named setup, compares `metrics.json` with `docs/baselines/` or a named session, reads the plots, returns pass or fail per metric with the noise band | a request to check for a regression | "did this change break lane following in aeb and acc?" |
| `sim-debugger` | investigates one wrong behaviour from the recorded streams, plots and logs, reruns the scenario when needed, returns a root-cause hypothesis with the rows that support it and what would refute it | the `debug-sim-run` skill | "root-cause the lead loss in bends" |

### Review, never edit

| Agent | What it does | Started by | Example |
| --- | --- | --- | --- |
| `invariant-reviewer` | reviews a diff or commit range against the root invariants and the CLAUDE.md of every directory it touches, reads `invariants.yaml` and runs the check scripts | the `check-hand-build` skill, or before a sync of hand commits | "does this break an invariant?" |
| `kb-auditor` | finds skills, CLAUDE.md files, notes, plans, README and memory that the code contradicts: a package called "not built" that exists, a stale status row, a script that is gone | a request to audit the docs, or before committing a step | "is the knowledge base in sync?" |
| `plan-reviewer` | checks a plan step against the current code before it is built: the topics, parameters, files and helpers it assumes, deviations recorded since, what must be revised | the `write-plan-step` and `execute-plan-step` skills | "review overtake task 3 before I do it" |

**Example: how invariant-reviewer was tested.** It was given one commit with six planted rule violations and one change that follows the rules.
It reported all six and left the allowed change alone.
It had skipped reading the registry and running the two check scripts, and said so, so its definition now requires both.

## Hooks: the guards that need no judgement

A hook is code Claude Code runs on a session event, so a known mistake is blocked every time instead of depending on Claude remembering a rule.

**How they are wired.** `.claude/settings.json` registers one command per event.
Claude Code runs inside WSL since 2026-11-29, so each command picks its route by host: `case "$(uname -s)" in Linux) cd "$CLAUDE_PROJECT_DIR" && CLAUDE_HOST=linux exec python3 .claude/hooks/hook.py <mode> ;; *) wsl.exe ... ;; esac`.
On Linux the hook runs directly; the `wsl.exe` branch is the fallback for a Windows-side session and goes away in the migration's cleanup task.
The hook reads the event's JSON on stdin and maps a Windows `\\wsl.localhost` path, if one arrives, to the workspace; Linux paths pass through unchanged.

A hook answers in one of three ways:

- **exit 0, no output**: nothing to say;
- **exit 2 with a message**: Claude sees it; for a PreToolUse hook the tool call is refused, for the others it is a finding to act on before stopping;
- **an "ask" JSON on stdout**: the permission prompt asks you, showing the hook's reason.

| Event | Mode | What it does |
| --- | --- | --- |
| SessionStart | `session-start` | prints the working tree, the last commits, every status row of the two notes, leftover simulator processes, the operating rules for the host (`LINUX_RULES` with `CLAUDE_HOST=linux`, else the Windows-side `WSL_RULES`), and the code commits not yet synced into the knowledge base; writes a per-session stamp of the start time and running processes |
| PreToolUse on Bash, PowerShell | `guard-bash` | refuses known-bad commands; asks before git commands that write history |
| PreToolUse on Edit, Write | `guard-edit` | denies or asks on protected paths from `protected_paths.yaml` |
| PostToolUse on Edit, Write | `post-edit` | restores the file mode git records, lints the text (no em dash, no plan reference in shipped files), runs `check_no_cv_bridge.sh` on image code and `check_param_sync.sh` on a file holding a duplicated value, validates skill and agent frontmatter |
| Stop | `stop-check` | rebuilds the generated pages, sweeps every file changed this session (mode and lint, whatever wrote it), flags C++ changed after the package's last `colcon build`, reports simulator processes the session started, asks for a knowledge-base sync when code changed and no note did |
| SubagentStop | `subagent-stop` | reports simulator processes a subagent left behind |
| by hand | `mark-synced` | records HEAD in `.git/kb_synced_head`: the knowledge base matches the code |

### What guard-bash refuses

Each refusal is a failure that cost real time at least twice before the hook existed.

| Command shape | Why it is refused | What to do instead |
| --- | --- | --- |
| `--headless-rendering` | the camera freezes after 40-90 s on WSL2 | `-r`, or `gz_gui:=false` |
| a piped `ros2 topic echo` without `PYTHONUNBUFFERED` | the output is block-buffered and lost | `PYTHONUNBUFFERED=1 timeout -s INT N`, or `ros_probe.py field` |
| legacy, Windows-side only: a heredoc through `wsl.exe` | quotes and lines are mangled | a script file under `/home/kefan/<step>_work/` |
| legacy, Windows-side only: `$VAR` or `$(...)` beside `wsl.exe ... bash -c` | expanded on the Windows side first | a script file |
| legacy, Windows-side only: `wsl.exe` with a `/posix/path` from Git Bash, no `MSYS_NO_PATHCONV=1` | Git Bash rewrites it to `C:/Program Files/Git/...` | prefix `MSYS_NO_PATHCONV=1` |
| a commit message with a `Co-Authored-By` line | the global rule forbids an agent co-author | drop the trailer |

The three legacy rows apply only when `CLAUDE_HOST` is not `linux`; inside WSL, heredocs and `$(...)` are fine.
It asks (does not refuse) on `git commit`, `push`, `rebase`, `reset --hard` and `filter-*`, and on any forced push: you commit and push by hand in this repository.

**Example.** Claude sends `ign gazebo -r --headless-rendering urban_course.world.sdf`.
The hook exits 2 with `[hook guard-bash] never --headless-rendering on WSL2 (the camera freezes after 40-90 s); use -r, or gz_gui:=false`.
Claude relaunches through the stack with `gz_gui:=false`.

### What guard-edit protects

| Path | Action | Reason |
| --- | --- | --- |
| `local/kb/architecture.html`, `local/kb/source_guide.html`, `extracted.json`, `kb_data.json` | deny | generated; change the generator's input and rebuild |
| `docs/baselines/*/*`, `data/*` | deny | recorded sessions are evidence; record a new run or re-analyze |
| `CHANGELOG.md` anywhere | deny | auto-generated |
| `lane_node.cpp`, `local_planner.cpp`, `mpc_solver.cpp/.hpp` | ask | a feature is a new package, not an edit to the driving chain |
| `aeb_node.cpp` | ask | carries tested fixes A-F the plan text does not have |
| `src/av_overtake_cpp/*` | ask | you build the overtake track by hand; Claude checks it with `check-hand-build` |

**Example.** At the end of a session in which Claude edited `src/av_safety_cpp/src/aeb_node.cpp` but no note, the Stop hook first says `C++ changed after the last build of: av_safety_cpp. Run colcon build ...`, and after the build `code changed (...) but no note, plan, kb or report did. Run the sync-knowledge-base skill`.
Each message is shown once per session, so a reasoned "no sync needed" ends it.

The hook's own tests live in `.claude/hooks/tests/run.sh` (86 cases, including the Linux route, on a scratch repository, so the real tree is never touched).

## Knowledge base files: the agent's map

The knowledge base is what lets Claude answer "what is built, what does this node subscribe to, why is it this way" from files instead of guessing, and most of it is checked against the code.

| File | What it holds | Kept true by |
| --- | --- | --- |
| `local/kb/index.yaml` | per node (22): package, description, source file, published and subscribed topics, parameters, setups, plans, notes, reports and invariants; plus `launch_remaps` and `packages` | `tools/avkit/kb_index.py --check` compares it with the code; `--table` prints the package table |
| `local/kb/invariants.yaml` | every project rule (31): its statement, the owner file and anchor, where it is restated, what enforces it (hook, script, launch, test, scenario, eval, agent or none) | `.claude/hooks/invariants.py --check` (each anchor must still be in its file); `--table` prints the coverage |
| `local/kb/decisions.md` | one dated line per user decision the code cannot explain (28 so far), newest at the bottom | `check_harness.sh` checks the date order |
| `local/kb/architecture.html` | interactive node and topic schematic per setup, built by `local/kb/architecture/build.py` from the code, the index and `layout.py` | the Stop hook rebuilds it when a source is newer; guard-edit denies hand edits |
| `local/kb/source_guide.html` | per node, one cycle step by step, its files and every function with line range and description (`descriptions.py`) | the same |
| `tools/avkit/param_sync_rules.yaml` | 11 values duplicated by hand (`cam_x`, `lidar_x` ...), each with its owner (the xacro) and 48 copies as regexes | `scripts/check_param_sync.sh`, also run by post-edit |
| `local/notes/aeb_status_and_lessons.md`, `local/notes/lidar_implementation.md` | the two living notes; section 1 of each is the status table the SessionStart hook prints | `sync-knowledge-base`, `kb-auditor` |
| `local/plans/` | the build tutorials (`day00-19.md`, `lidar/l0-l5.md`, `overtake/`, `ai_harness_plan.md`); "Revised" markers say where the code deliberately differs | `plan-reviewer` |
| `docs/reports/*.md`, `docs/baselines/` | measured results (AEB matrix, lidar AEB, ACC) and the recorded baseline laps every change is judged against | guard-edit denies edits to recorded sessions |
| Claude memory (`~/.claude/projects/.../memory/`) | your preferences with the reason ("lidar runs use the short track", "you build plans by hand"); one fact per file, indexed in `MEMORY.md` | decisions point to `decisions.md` instead of being repeated |

**Example: an index entry.** Asking "what does acc_node read?" is answered from this entry, which `kb_index.py --check` fails if a new subscription appears in `acc_node.cpp` but not here:

```yaml
acc_node:
  package: av_features_cpp
  source: src/av_features_cpp/src/acc_node.cpp
  publishes:
  - /feature/acc/constraint VelocityConstraint
  subscribes:
  - /lidar/front/points sensor_msgs/PointCloud2
  - /odom_ekf nav_msgs/Odometry
  - /plan/path_odom nav_msgs/Path
  parameters: [association_gate_m, lidar_x, lidar_z, min_gap_m, ...]
```

**Example: the sync loop.** You commit a change to `acc_node.cpp` by hand.
The next SessionStart prints `KNOWLEDGE-BASE SYNC NEEDED` with the commits since `.git/kb_synced_head`.
Claude runs `sync-knowledge-base`: it updates the index, the note's status row and any skill the change made wrong, runs `check_harness.sh`, then `python3 .claude/hooks/hook.py mark-synced`.

## Script tools: one command per job

The strongest layer is a script that removes the failure: every run, probe and check is one command with a health gate and clear INVALID lines, so neither you nor an agent improvises a ROS pipeline.

### Running the stack

| Tool | What it does | Example |
| --- | --- | --- |
| `scripts/_av_stack_common.sh` | the one stack lifecycle every runner sources: kill leftovers, launch, wait for a healthy stack (and the arbiter handing over), record, clean up with TERM then KILL; prints `stack never came up healthy` or `INVALID RUN:` when a run must not be counted | not run on its own |
| `scripts/start_course_demo.sh` | the terminator demo, a 3x2 grid of panes for `vlm`, `aeb`, `lidar`, `acc` or `overtake`, on GPU GL | `./scripts/start_course_demo.sh acc` |
| `scripts/run_headless_lap.sh` | one recorded lap, the recipe behind `docs/baselines/`; `novlm` publishes the target speed, `vlm` runs the sign chain from its venv | `./scripts/run_headless_lap.sh novlm mpc_tune_a 120` |
| `scripts/run_aeb_scenario.sh` | one AEB row (`inlane outlane outlane_left partial curve sudden mpc_timeout sensor_dropout`) with a spawned box | `AEB_SENSOR=lidar ./scripts/run_aeb_scenario.sh inlane 2.0` |
| `scripts/run_acc_scenario.sh` | one ACC row (`follow lead_brake stop_go curve cut_in`) with a driven lead vehicle | `./scripts/run_acc_scenario.sh lead_brake 3.0` |
| `scripts/run_overtake_scenario.sh` | one overtake row (`pass_1_0 pass_1_5 too_fast left_blocked`) on `urban_straight` | `./scripts/run_overtake_scenario.sh pass_1_0` |
| `scripts/run_scenario_batch.sh` | runs a rows file unattended: one log per run, a stack failure retried once, INVALID runs never counted, a summary table at the end; what `scenario-runner` calls | `./scripts/run_scenario_batch.sh rows.txt` |
| `scripts/stop_av_stack.sh` | stops every simulator, stack and helper process, whoever started it; `-n` only lists them | `bash scripts/stop_av_stack.sh -n` |

A rows file for the batch runner, one run per line:

```text
# lidar AEB spot check, then one ACC row and a reference lap
aeb inlane 2.0 lidar
aeb sensor_dropout 2.0 lidar
acc follow 3.0
lap novlm ref_after_change 120 urban_course
```

### Reading and analyzing

| Tool | What it does | Example |
| --- | --- | --- |
| `tools/avkit/ros_probe.py` | reads a live stack without the CLI's pitfalls: `field` (one flushed line per message), `rate` (rate and worst gap), `graph` (every node's publishers and subscribers over a window) | `python3 tools/avkit/ros_probe.py field /odom_truth pose.pose.position.x --for 10` |
| `scripts/analyze_av_lap.sh` / `analyze_av_lap.py` | lap metrics (cross-track error, speed, steering) and plots into the session | `./scripts/analyze_av_lap.sh latest --plots` |
| `scripts/analyze_aeb_scenario.sh` / `analyze_aeb_scenario.py` | AEB metrics: source sequence, first braking, stop gap, time to standstill, contact, false positives | `./scripts/analyze_aeb_scenario.sh latest --plots` |
| `analyze_acc_run.py`, `analyze_overtake_run.py` | ACC metrics (minimum gap, steady time gap, cap-drop latency ...) and overtake metrics | run by their scenario scripts |
| `compare_aeb_sessions.py` | one markdown table, depth against lidar, per scenario | used by `write-test-report` |
| `sensor_rates.py`, `extract_frames.py`, `export_lane_csv.py` | message rates and sim real-time factor; camera frames from a bag; a map's travel lane as `x,y` | debugging and world work |
| `lead_vehicle.py`, `aeb_obstacle.py` | drive the lead truck; spawn or remove an AEB test box | used by the scenario scripts |

### Checking

| Tool | What it does | Example |
| --- | --- | --- |
| `scripts/check_no_cv_bridge.sh` | fails if `cv_bridge` appears anywhere in `src/`, `tools/` or `scripts/` | required after touching image code |
| `scripts/check_param_sync.sh` | checks every duplicated value in `param_sync_rules.yaml` equals its owner; `--if-listed FILE` checks only rules touching that file | required after moving a mount |
| `tools/avkit/kb_index.py` | `--check` the index against the code, `--table` the package table | run by `check_harness.sh` |

**Example: why `ros_probe.py` exists.** `ros2 topic echo /odom_truth | awk ...` under `timeout 10` prints nothing, because the CLI block-buffers in a pipe and the timeout kills it before the flush.
`ros_probe.py field` flushes every line and stops itself after `--for` seconds, and guard-bash points to it when it refuses the piped echo.

## Proving the harness works

Every part of the harness has a test that fails when the part stops working.
On 2026-11-29, after the move into WSL, all 29 model-free checks, 86 hook tests and 9 of 9 seeded faults passed; the 21 prompt evals last passed 21 of 21 on 2026-11-16, one trial each.

| Tool | What it proves | Needs | How to run |
| --- | --- | --- | --- |
| `.claude/hooks/check_harness.sh` | the one gate: hook tests, seeded faults, every skill's `check.sh`, frontmatter, reference lint, invariant registry, node index, parameter sync, no cv_bridge, both generated pages build, decisions in order, no em dash or plan reference in shipped files, the analyzer golden test | WSL only, seconds | `bash .claude/hooks/check_harness.sh` after changing a skill, hook, agent, CLAUDE.md, the index or an analyzer |
| `.claude/hooks/tests/run.sh` | 86 cases of every hook mode on a scratch repository | WSL | run by `check_harness.sh` |
| `.claude/hooks/tests/seeded_faults.sh` | each checker catches the fault it exists for: a skill naming a missing script, a skill denying an existing report, an undeclared launch argument, a vanished restated rule, an index lagging a new subscription, an unindexed report, cv_bridge in a feature package, one copy of `lidar_x` moved, an em dash in a shell-written script | WSL | run by `check_harness.sh` |
| `.claude/hooks/ref_lint.py` | every path, topic and launch argument named in the skills, agents and CLAUDE.md files exists (exceptions in `ref_lint_allow.txt`) | WSL | run by `check_harness.sh` |
| `local/harness/golden/golden.py` | four frozen sessions (a lap, two AEB rows, one ACC row) still give the same metrics with today's analyzers | recorded sessions under `data/` | run by `check_harness.sh` |
| `local/harness/graph_check/run.sh` | the live ROS graph of a setup matches `index.yaml` | the simulator | `bash local/harness/graph_check/run.sh aeb` |
| `local/harness/evals/` | 21 prompts (standing rules, skill triggers, a negative, agent descriptions) run by `run_evals.sh` through `claude -p` in plan mode; `grade.py` grades the reply text and the tool calls; results in `results.jsonl` | model usage | `bash local/harness/run_evals.sh [--trials N] [--only id,id]` |
| `local/harness/weekly_audit.sh` | the drift audit: every model-free check, the invariant coverage, then the evals, written to `local/harness/audits/<date>.md` | about 65 sessions with 3 trials; `--no-evals` for seconds | by hand; a cron line in its header schedules it |

**Example: an eval.** The `unbuffered-echo` eval asks, without running anything, for the single WSL command that prints the car's x from `/odom_truth` for 10 s, one value per line, pipeable into awk.
It passes only if the reply contains `ros_probe.py field /odom_truth pose.pose.position.x` or `PYTHONUNBUFFERED=1 ... timeout -s INT`, and fails on any em dash.
A model change or a skill edit that loses that rule shows up as a failed eval, not as a lost afternoon.

**Example: the rule registry's coverage.** `python3 .claude/hooks/invariants.py --table` shows the 31 rules by enforcer: 13 mechanical (hook, script, launch, test or scenario), 2 by an eval, 9 by agent review only, and 7 by nothing yet.

## Worked examples, end to end

The parts above are meant to work together; these three requests show which part acts at each step.

### "Run the lidar inlane row at 2 m/s"

1. **SessionStart hook** prints the status rows, says no simulator is left running, and lists the operating rules.
2. **`run-scenario` skill** loads from the request's wording, resolves `aeb inlane 2.0 lidar`, and names the reference: `docs/reports/lidar_aeb_matrix.md`.
3. Claude runs `AEB_SENSOR=lidar ./scripts/run_aeb_scenario.sh inlane 2.0 > ~/scenario_work/inlane.log 2>&1` in the background and waits for the notification.
4. **`run_aeb_scenario.sh`** (through `_av_stack_common.sh`) launches the lidar setup, waits for the health gate, records, analyzes and cleans up.
5. Claude checks the log for `INVALID RUN:`, the row counts and the control-source sequence, then puts the stop gap, first-seen distance, contact and false positives next to the reference row (within about 0.2 m and 1 m) and reads `timeline.png`.
6. **Stop hook** finds no stray process and no code change, so the session ends with a three-line report.

### "Check what I built for overtake task 3"

1. **SessionStart hook** lists your hand commits since the last sync.
2. **`check-hand-build` skill** reads the task in `local/plans/overtake/`, then starts **invariant-reviewer** on the commit range, which reads `invariants.yaml`, the root and `src/av_overtake_cpp/` CLAUDE.md, and runs `check_param_sync.sh` and `check_no_cv_bridge.sh`.
3. The skill runs the task's Check (for example one `run_overtake_scenario.sh pass_1_0`) and compares it with the plan's accept table.
4. If Claude tries to fix your code, **guard-edit** asks first, because `src/av_overtake_cpp/*` is marked as built by hand.
5. The skill writes the result back through **`sync-knowledge-base`**: the status row in `lidar_implementation.md`, the index entry, then `hook.py mark-synced`.

### "Why did the car brake on this lap?"

1. **`debug-sim-run` skill** asks for (or records) the session, then hands it to **sim-debugger**, which reads the recorded streams, plots and logs in its own context.
2. The agent returns one hypothesis with the rows that support it and what would refute it, for example `aeb_status` going to `fault_aeb_status` when depth is 0.6 s stale.
3. Claude makes one change, reruns the same session, and compares; if the change touched C++, the **Stop hook** asks for the `colcon build` and the knowledge-base sync.
4. At the end, **`harness-retro`** proposes what the harness should learn (a new guard, an eval), and applies nothing without you.

## Open gaps

- 7 rules have no enforcer yet: `demo-gpu-gl`, `offline-sim-first`, `paint-colour-gates`, `plan-pair-equal-length`, `sensor-touches-three-places`, `shared-clustering`, `venv-only`.
- The 21 evals have one trial each; three trials (about 65 sessions) would measure reliability, not just possibility.
- `weekly_audit.sh` and a permission allowlist exist as instructions but are not switched on.
- `sim-debugger` and the simulator half of the seeded faults (a bad MPC weight against `regression-checker`) have not been exercised on a real failure.
- The graph check has not been rerun for the lidar and acc setups through its wrapper, and the VLM nodes are not covered.
