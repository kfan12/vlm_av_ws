---
name: wsl-ros-ops
description: This skill should be used whenever Claude runs ros2, colcon, Gazebo, python3 or a script under ~/vlm_av_ws, reads ROS topics in a pipe, launches or stops the simulator, or finds a sim left running; it holds the operating rules that failed repeatedly before. Claude Code runs inside WSL; the last section covers a legacy Windows-side session. Last verified 2026-12-11.
---

# Operating the WSL workspace

The workspace is `/home/kefan/vlm_av_ws` in WSL (Ubuntu 22.04).
Claude Code runs inside WSL since 2026-11-29 (VS Code WSL window or a WSL terminal), so ROS, colcon and Gazebo are on the same side as Claude.
If `uname -s` does not print `Linux`, this is a Windows-side session: follow the last section.

## Running commands

- Commands run directly in bash from `~/vlm_av_ws`; quotes, `$`, pipes, loops and heredocs work as usual.
- Longer or reusable work goes into a script under `/home/kefan/<step>_work/`, so it can be rerun and read later.
- **Long runs** (a lap, a matrix, a scenario): `run_in_background: true`, then wait for the completion notification; do not poll or sleep.
  Write the run's output to a log file and read that file at the end.

## Reading ROS topics

- Use `python3 tools/avkit/ros_probe.py`: `field TOPIC FIELD --for 10` prints one flushed `t value` line per message and ends by itself, `rate TOPIC... --for 10` gives rate and worst gap, `graph --for 30` the nodes with their publishers and subscribers (the CLI's `ros2 node list` sees only part of the graph here).
- If `ros2 topic echo` must be used in a pipe, it is block-buffered: `PYTHONUNBUFFERED=1 timeout -s INT 20 ros2 topic echo /topic msg/Type --field x | awk ...`.
  A plain `timeout` sends TERM and the buffered output is lost; Ctrl-C on a pipeline kills the consumer before it prints.
- A scripted `ros2 topic echo` gets `--no-daemon` and an explicit message type: a stale daemon lists no topics, and a daemon whose context has shut down fails every call into it with `xmlrpc.client.Fault ... !rclpy.ok()` (seen 2026-11-22; `ros2 daemon stop; ros2 daemon start` clears it for interactive use).
- Every echo and hz in a script gets a `timeout`.

## Editing files

- The `post-edit` hook restores the file mode git records and sets the executable bit on a new file that starts with a shebang; the Stop hook does the same for files written through a shell.
  Check `git diff --summary` for `mode change` before a commit anyway.
- Some paths are guarded (`.claude/hooks/protected_paths.yaml`): generated pages, baseline and recorded sessions are refused; the driving chain, `aeb_node.cpp` and the hand-build targets ask the user first.
- Read PNGs (plots, debug frames) with the Read tool and look at them; a metric can pass while the plot shows the problem.

## Processes

- Before any launch: `bash scripts/stop_av_stack.sh -n` lists what is running.
  Leftovers block the busy guard or double a topic (two lead bridges forward `/lead/cmd_vel` twice).
- Stop everything with `bash scripts/stop_av_stack.sh` (the runners' process list, TERM then KILL, including a GUI Gazebo's server and client, which a terminal hangup never reaches).
- If the permission mode refuses it, do not look for another way to kill the processes: report the PIDs and what they block, and ask once.
- The Stop hook reports simulator processes this session started and left running; stop them or say why they stay.
- A batch of runs: `scripts/run_scenario_batch.sh ROWS_FILE`, never a hand-written loop.
- `git commit`, `push` and history rewrites ask the user (the `git-guard` rule); the user commits by hand, and a commit message never carries an agent co-author line.
- Never start a GUI Gazebo from a background shell; use `gz_gui:=false` for unattended runs.

## Environment

- `source /opt/ros/humble/setup.bash && source ~/vlm_av_ws/install/setup.bash` in every script; `export PYTHONNOUSERSITE=1` for system Python that imports `cv2`.
- `CYCLONEDDS_URI` stays unset; a shell with a different value cannot see the stack.
- The WSL wall clock can step by about a second; sim time (`/clock`) is what recordings use.

## Windows-side session (legacy)

Only for a Claude Code session running on Windows that reaches the workspace through `\\wsl.localhost\Ubuntu-22.04\home\kefan\vlm_av_ws`; kept until the Windows route is removed.

- **One-liners:** `MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu-22.04 -- bash -lc "cd ~/vlm_av_ws && <command>" < /dev/null`.
  `MSYS_NO_PATHCONV=1` stops Git Bash rewriting `/home/...` arguments; `< /dev/null` stops anything that reads stdin from hanging.
- **Anything with quotes, `$`, pipes, loops or more than one line,** and any Python edit to a repo file: a script file under `/home/kefan/<step>_work/` (written through the UNC path), run with `MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu-22.04 -- bash /home/kefan/<step>_work/x.sh < /dev/null`.
  Inline heredocs and `$(...)` through `wsl.exe -- bash -lc '...'` get mangled silently; the `guard-bash` hook refuses them, and it refuses a Git Bash `wsl.exe` call with a `/posix/path` argument and no `MSYS_NO_PATHCONV=1` (the path would become `C:/Program Files/Git/...`).
- **PowerShell** is for Windows-side things only (listing the memory directory, `Start-Process` when a WSL process must outlive the call).
- The Edit and Write tools drop the executable bit on the share; the hooks above restore it.
- `mkdir` under `//wsl.localhost/.../tmp` does not work; symlinks under `install/` give I/O errors through the UNC path.

## How to check this skill is still right

```bash
bash .claude/skills/wsl-ros-ops/check.sh
```
