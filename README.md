# vlm_av_ws

A ROS2 (Humble) + Gazebo (Fortress) autonomous-driving simulation: a full-size sedan drives a generated urban road course with vision-based lane perception, a curvature-aware local planner and an OSQP model-predictive controller.
On top of that core, five demo modes show different features: a vision-language model that reads road signs, automatic emergency braking (AEB) on the depth camera or on a front lidar, lidar adaptive cruise control (ACC) behind a moving lead truck, and overtaking a slower truck through the left lane.
Alongside the stack, the repo carries a generated knowledge base and a [VS Code source guide](#the-source-guide-in-vs-code-review-claudes-edits-ask-about-the-code) that draws the code as a Simulink-style model and lets you review Claude Code's edits block by block.

This project is a continuation of [kfan12/vlm_robot_public](https://github.com/kfan12/vlm_robot_public), rebuilt around a full-size sedan (Ackermann steering, RGB-D front camera) and a more realistic generated road world.

**Status: under active development.** Expect frequent changes to perception, control and feature tuning.

## Demo modes

| Mode | What it shows | World (default) |
| --- | --- | --- |
| [**vlm**](#vlm-road-signs-set-the-speed) | Qwen2.5-VL reads road signs and turns them into speed caps and a stop | `urban_course` |
| [**aeb**](#aeb-emergency-braking-on-the-depth-camera) | emergency braking for a barrier in the lane, from the depth camera | `urban_course_roadblock` |
| [**lidar**](#lidar-emergency-braking-on-the-front-lidar) | the same emergency braking from a front lidar | `urban_course_roadblock` |
| [**acc**](#acc-adaptive-cruise-behind-a-lead-truck) | adaptive cruise control following a lead truck | `urban_course` |
| [**overtake**](#overtake-passing-a-slow-truck-through-the-left-lane) | overtaking a slower truck through the left lane | `urban_straight` |

The modes never run together; each is one command (see [Running the demos](#running-the-demos)).
The car steers by lane following; the features only ever limit its speed or stop it.
The one exception is overtake, which shifts the followed lane path into the left lane and back; it still never raises the speed.

### vlm: road signs set the speed

A vision-language model (Qwen2.5-VL-3B) reads the road signs along the course (right, left, winding, stop) from the front camera.
Each sign becomes a speed cap or a stop, so the car slows for the turns and the winding section and stops at the end of the course (straight -> right 90 -> winding S -> left 90 -> STOP).

| Gazebo simulation | RViz (lane debug image + planned path) |
| --- | --- |
| ![Gazebo](docs/snapshots/gazebo.png) | ![RViz](docs/snapshots/rviz.png) |

### aeb: emergency braking on the depth camera

A barrier blocks the lane ahead.
The lane-following chain does not know about it and keeps asking for speed, so stopping is entirely up to the AEB node, which watches the car's predicted path, and a control arbiter, which decides which command reaches the car.

![Gazebo: the sedan approaching the barrier in its lane](docs/snapshots/gazebo_roadblock.png)

The AEB debug image (in RViz) shows the predicted path's corridor, the safe braking distance (yellow line) and the obstacles, with the state in the banner:

| MONITORING: path clear | WARNING: obstacle ahead, advisory |
| --- | --- |
| ![AEB monitoring](docs/snapshots/AEB_Monitoring.png) | ![AEB warning](docs/snapshots/AEB_Warning.png) |
| **BRAKING: emergency stop** | **STOP_HOLD: held until the path is clear** |
| ![AEB braking](docs/snapshots/AEB_Braking.png) | ![AEB stop hold](docs/snapshots/AEB_Stop.png) |

If a sensor or odometry goes stale, AEB faults and the arbiter stops the car: no AEB means no driving.

### lidar: emergency braking on the front lidar

The same AEB, fed by a front-grille lidar instead of the depth camera; everything after the obstacle detection is shared, and in closed-loop tests both sensors stop the car in the same places.

![Lidar AEB braking for the barrier: Gazebo, the AEB and lane debug images, and the lidar cloud in RViz](docs/snapshots/AEB_Lidar.png)

Left, Gazebo; middle, the AEB debug image (`AEB lidar BRAKING`) and the lane debug image; right, RViz with the lidar cloud coloured by height and the arbiter's `ctrl: aeb` label above the car.

### acc: adaptive cruise behind a lead truck

A lead truck drives ahead in the ego lane.
ACC tracks it with the lidar and keeps a time gap behind it by lowering the car's speed limit; emergency braking stays with AEB, which still runs underneath.

![Lidar ACC following the lead truck into the right turn: Gazebo, the AEB and lane debug images, and the lidar cloud in RViz](docs/snapshots/ACC_Lidar.png)

Left, Gazebo: the sedan following the truck toward the right turn; middle, the AEB debug image (`AEB lidar MONITORING`: the truck is ahead, but outside the braking corridor) and the lane debug image; right, RViz with the lidar cloud and ACC's label above the car, `ACC: lead 10.5 m at 1.5 m/s, want 8.9 m` (the gap, the truck's speed and the gap ACC is closing to), while the MPC drives (`ctrl: mpc`).

ACC follows the truck through the turn without contact, but it is still being validated: its gap estimate sometimes reads a few metres short for a moment, and the car then slows down behind a truck it was following steadily.

### overtake: passing a slow truck through the left lane

On a long two-lane straight (both lanes in the same direction), a truck drives slower than the car's cruise speed in the right lane.
ACC follows it first; once the truck is clearly slower, the gap is right and the left lane is free far enough ahead, the overtake node shifts the lane path the car follows into the left lane, passes the truck and shifts back once the car is well clear of it.
ACC and AEB keep running underneath, and the overtake node adds its own speed limit during the manoeuvre.

The overtake debug image (top right in each snapshot) shows the camera view with the path the car is steered along as a ribbon in the state's colour, the tracked truck's box (green while the lidar sees it, orange while it is only predicted) and the state in the banner; left, Gazebo; bottom right, RViz with the lidar cloud.

| FOLLOW: behind the truck, waiting for the start conditions | PULL_OUT: shifting into the left lane |
| --- | --- |
| ![Overtake follow](docs/snapshots/Overtake_follow.png) | ![Overtake pull out](docs/snapshots/Overtake_pullout.png) |
| **PASS: in the left lane, beside the truck** | **PULL_IN: back into the right lane ahead of the truck** |
| ![Overtake pass](docs/snapshots/Overtake_pass.png) | ![Overtake pull in](docs/snapshots/Overtake_pullin.png) |

Beside the car the truck is outside the front lidar's view, so the decision to pull back in rests on a prediction of where the truck is, with a margin for the truck speeding up meanwhile.
If the truck speeds up during the manoeuvre the car aborts, drops back behind it and waits before trying again; an obstacle standing in the left lane keeps it from pulling out until the obstacle is behind it.
The manoeuvre assumes a straight road, which is why it runs on its own world.

## Knowledge base

Two generated HTML pages under `local/kb/` describe the code as it is now; open either in a browser.

[`local/kb/architecture.html`](local/kb/architecture.html) is an interactive schematic of the nodes and topics.
Pick a setup (vlm, aeb, lidar, acc) to see which nodes run and how sensor data, paths, speed caps and commands flow between them; click a node for its topics.

[`local/kb/source_guide.html`](local/kb/source_guide.html) walks through each node: what one cycle does step by step, the source files it is built from, and every function with its line range and a short description, with a search over all functions.
Click a function to open it as a Simulink-style block: inputs on the left (parameters, member state it reads, the topic or timer that triggers it), outputs on the right (return value, out-parameters, member state it writes, topics it publishes).
Every pin is wired to the functions at the other end, also across nodes through topics and launch remaps, so a signal can be followed block by block, for example from `local_planner` through `/plan/path_odom` into the MPC.
Each node also gets a parameter table: every calibration value with its code default and the value it actually runs with in each setup (from the package YAML and the launch overrides), the hand-synced extrinsics marked, and links to the functions that read it.
Clicking a pin draws that signal alone, with the blocks it comes from and goes to, and the function's source sits under its block, with every call site linked to the called block.

| architecture.html | source_guide.html |
| --- | --- |
| ![Architecture](docs/snapshots/architecture.png) | ![Source guide](docs/snapshots/source_guide.png) |

The source guide's **Model** view draws the whole code base as nested block diagrams, like a Simulink model.
The top level is the system: the node groups, Gazebo with its bridges, the EKF and the speed script, joined by the topics between them, so the closed loop from the sensors to `/cmd_vel` and back into the simulator is visible at a glance.
Clicking a block opens the level inside it: a group shows its nodes, a node shows its entry points (subscription and timer callbacks, the constructor), and a function shows the functions it calls plus an "inline code" block for its own statements.
Each level keeps going down until a leaf function that calls no other scanned function, which opens its function block and source.
Every level shows its signal wires: topics between nodes, member state one callback writes and another reads, and inside a function the arguments, return values and member state handed from one call to the next in source order (inside `LaneNode::ingest`, the depth image goes from `as_depth` into `estimate_pitch`, then through the inline smoothing into `make_T_base_cam`).
A wire that carries several signals is drawn thick like a Simulink bus, and clicking a wire or port lists its signals.
Hovering a block shows a card with its summary, what it does, what calls it and what it calls; hovering a port or a wire shows each signal's description, its type, where it comes from and every consumer (for a topic, its publishers and subscribers across the stack in the chosen setup).
A setup filter (vlm, aeb, lidar, acc, overtake) shows only what runs in that setup, launch remaps included; configuration wires (fields only the constructor writes) are hidden unless switched on; breadcrumbs, Backspace and shareable `#model=` links navigate the levels.
The levels are built by `local/kb/source_guide/hier.py` from the same wiring as the function blocks.

![Source guide model view, system level in the aeb setup: Gazebo, localization, EKF, perception, planning, control and AEB joined by their topics](docs/snapshots/source_guide_model_system.png)

![Source guide model view, one level down in aeb_node: each sensor callback stores its input as member state, the timer callback reads it, runs the AEB logic and publishes the command and status](docs/snapshots/source_guide_model_node.png)

Both pages are built from a scan of the code, not written by hand.
The architecture page combines that scan with the node index (`local/kb/index.yaml`) and a layout file (`local/kb/architecture/layout.py`); the source guide adds the comment above each function (a summary, details, and `@param` / `@return` notes shown on the block's pins), the node write-ups and one line per topic (`local/kb/source_guide/descriptions.py`), the comment at each member field's declaration, and derives the block wiring from the C++ syntax tree (libclang, through the `clang` Python bindings: `pip3 install --user clang==20.1.5`) and the Python `ast` module.
The same build writes the facts as `local/kb/kb_data.json` for agents and scripts; `tools/avkit/kb_query.py` answers from it (`node`, `fn`, `callers`, `callees`, `topic`, `param`, `field`, `route`, `search`, text or `--json`) and warns when a source changed after the build.
A Claude Code Stop hook (`.claude/hooks/hook.py`) rebuilds a page whenever any of its sources is newer than the page, so the pages follow the code without a manual step.
When a build finds a gap, such as a topic edge with no route, a node with no position or a function with no description, the hook reports it so it gets filled in.
To rebuild by hand: `python3 local/kb/architecture/build.py` and `bash local/kb/source_guide/build.sh`.

### The source guide in VS Code: review Claude's edits, ask about the code

[`tools/vscode_source_guide/`](tools/vscode_source_guide/) opens the source guide in a VS Code panel ("AV: Open Source Guide"; `bash tools/vscode_source_guide/install.sh` packs and installs it).
File and line references open the editor, and "AV: Reveal in Source Guide" (`Ctrl+Alt+G`) shows the function under the cursor.

After each Claude Code turn that changed files, the panel marks the changed blocks in the model view, at every level that holds them, and opens their lines in the editor beside it; `Ctrl+Alt+]` steps from one change to the next.
Each change can be approved (its hunk is staged in git) or reverted (only Claude's hunk goes back to the text before the turn, your own edits stay), from the graph, the change bar or a code lens in the editor, and Claude hears what you decided at your next prompt.
A Claude Code hook records the changes against snapshots taken at session start and at each prompt (`.claude/hooks/agent_changes.py`).

![Source guide in VS Code: Claude's last turn changed two functions of control_arbiter_node; the change bar steps through them with approve and revert, the constructor block is marked as changed and the timer callback as holding a change](docs/snapshots/source_guide_changes.png)

Right-clicking a block, a wire, a port or lines in a function's source (Ctrl+right-click adds more) opens a note card with three choices.
**Ask Claude** starts a separate read-only Claude run (it can only read, search and query the knowledge base) that answers in the panel with `file:line` links, follow-ups included.
**Ask Claude to change** sends the request to the Claude Code session in the terminal, which makes the change, replies in the thread, and shows its edits on the same blocks for approve or revert.
**Comment** keeps a note that Claude sees once, at the next prompt.
The Notes drawer lists the threads with their status; noted blocks carry a count badge and noted wires are dotted.
Notes are private to your clone (`.git/source_guide_notes/`) and never committed.

![Source guide notes drawer on control_arbiter_node: a change request Claude answered after fixing a comment, and a comment turned into a question with a follow-up, its wire drawn dotted in the graph](docs/snapshots/source_guide_notes.png)

The panel's own README, [`tools/vscode_source_guide/README.md`](tools/vscode_source_guide/README.md), has the details.

## How it works

### System architecture

Every box is a ROS2 node, tied together only by topics.
Solid arrows run in every mode; dashed arrows only in the modes named on them.

```mermaid
flowchart LR
    subgraph SIM["Gazebo simulation"]
        CAR["sedan<br/>camera, depth, odometry, IMU"]
        LIDAR["front lidar<br/>(lidar, acc, overtake)"]
        LEAD["lead truck<br/>(acc, overtake)"]
    end

    subgraph PERC["Perception and planning"]
        EKF["ekf_node<br/>wheel odom + IMU"]
        LANE["lane_node<br/>lane detection"]
        PLAN["local_planner<br/>path + speed profile"]
    end

    subgraph FEAT["Features"]
        VLM["vlm_sign_node +<br/>sign_maneuver_node"]
        TGT["fixed target speed"]
        ACC["acc_node"]
        OT["overtake_manager<br/>(overtake)"]
        COORD["trajectory_coordinator"]
    end

    subgraph CTRL["Control and safety"]
        MPC["mpc_tracker_v2"]
        AEB["aeb_node"]
        ARB["control_arbiter"]
    end

    CAR -->|camera, depth| LANE
    CAR -->|odometry, IMU| EKF
    EKF --> LANE
    EKF --> MPC
    LANE -.->|"lane path (vlm, aeb, lidar, acc)"| PLAN
    LANE -.->|"lane path (overtake)"| OT
    OT -.->|"shifted lane path (overtake)"| PLAN
    LIDAR -.->|"cloud (overtake)"| OT
    OT -.->|"overtake limit (overtake)"| COORD
    PLAN -->|"/plan/*"| MPC

    CAR -.->|"camera (vlm)"| VLM
    VLM -.->|"speed cap (vlm)"| MPC
    TGT -.->|"target speed (aeb, lidar, acc, overtake)"| MPC

    PLAN -.->|"/plan/* (acc, overtake)"| COORD
    TGT -.->|"cruise limit (acc, overtake)"| COORD
    LIDAR -.->|"cloud (acc, overtake)"| ACC
    ACC -.->|"ACC limit"| COORD
    COORD -.->|"authorized plan (acc, overtake)"| MPC

    CAR -.->|"depth (aeb)"| AEB
    LIDAR -.->|"cloud (lidar, acc, overtake)"| AEB
    MPC -.->|"nominal command (aeb, lidar, acc, overtake)"| ARB
    MPC -.->|"predicted path (aeb, lidar, acc, overtake)"| AEB
    AEB -.->|"status + emergency command"| ARB

    MPC -.->|"/cmd_vel (vlm)"| CAR
    ARB -.->|"/cmd_vel (aeb, lidar, acc, overtake)"| CAR
```

### Who decides the speed and the command

Speed features only lower the planner's speed profile before the MPC; the arbiter then decides, every tick, which command reaches the car.

```mermaid
flowchart TD
    P["planner speed profile"] --> MIN{"take the lowest<br/>valid limit"}
    L1["sign cap (vlm) or<br/>fixed target speed"] --> MIN
    L2["ACC limit (acc, overtake)"] --> MIN
    L3["overtake limit (overtake)"] --> MIN
    MIN -->|"a required limit missing (acc, overtake)"| HOLD["hold at 0"]
    MIN --> MPC["MPC tracks path + limited speed"]
    HOLD --> MPC
    MPC --> E{"manual e-stop?"}
    E -->|yes| STOP1["stop"]
    E -->|no| A{"AEB emergency?"}
    A -->|yes| AEBCMD["AEB command: brake to 0"]
    A -->|no| F{"AEB status missing<br/>or FAULT?"}
    F -->|yes| STOP2["stop"]
    F -->|no| M{"MPC command fresh?"}
    M -->|yes| GO["MPC command"]
    M -->|no| STOP3["stop"]
```

In the vlm mode there is no AEB and no arbiter: the MPC's command goes to the car directly.

### AEB state machine

```mermaid
stateDiagram-v2
    [*] --> MONITORING
    MONITORING --> WARNING: obstacle in the path,<br/>TTC or distance getting short
    MONITORING --> BRAKING: collision risk<br/>(TTC and distance inside d_safe)
    WARNING --> BRAKING: collision risk
    WARNING --> MONITORING: clear for 0.5 s
    BRAKING --> STOP_HOLD: car stopped
    STOP_HOLD --> MONITORING: path empty for 1 s
    MONITORING --> FAULT: sensor or odometry stale
    WARNING --> FAULT: sensor or odometry stale
    BRAKING --> FAULT: stale (brake stays latched)
    STOP_HOLD --> FAULT: stale (hold stays latched)
    FAULT --> MONITORING: inputs fresh again
    FAULT --> BRAKING: fresh again, was braking
    FAULT --> STOP_HOLD: fresh again, was holding
```

Entering WARNING or BRAKING needs the condition on 3 ticks in a row, so one noisy frame never triggers a brake; BRAKING never releases while the car is moving, and a fault never releases a brake or a hold.

### ACC pipeline

```mermaid
flowchart LR
    C["lidar cloud"] --> K["obstacle clusters<br/>(shared with AEB)"]
    K --> N["nearest cluster ahead<br/>within the lane"]
    N --> T["tracker:<br/>gap + lead speed"]
    T --> D["desired gap =<br/>5 m + 1.8 s x speed"]
    D --> CAP["speed limit =<br/>lead speed + 0.3 x (gap - desired)"]
    CAP --> V["VelocityConstraint<br/>to the coordinator"]
```

No lead means no limit; a gap under 3 m means a limit of 0.

### Overtake state machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> FOLLOW: slower vehicle ahead
    FOLLOW --> IDLE: vehicle lost or<br/>no longer slower
    FOLLOW --> PULL_OUT: slower for 3 s, gap 6-15 m, lane steady,<br/>left lane and road free for the whole pass
    PULL_OUT --> PASS: in the left lane
    PASS --> PULL_IN: 5 m clear of the predicted truck front,<br/>right lane seen free ahead
    PULL_IN --> IDLE: back in the right lane
    PULL_OUT --> ABORT: vehicle sped up, left lane blocked<br/>or lane perception unsteady
    PASS --> ABORT: the same before alongside,<br/>or the pass taking over 40 s
    ABORT --> INHIBIT: dropped back and shifted back<br/>behind the measured truck
    INHIBIT --> IDLE: 20 s later
```

The node owns the lane path the planner follows: outside a manoeuvre it passes the lane path through unchanged, during one it shifts it 3.5 m to the left and back, each shift a smooth (quintic) blend over 4.7 s of driving and at least 12 m.
Its speed limit is a required one: if the node stops, the coordinator holds the car, in either lane.

## Running the demos

Build once:

```bash
cd ~/vlm_av_ws
colcon build --symlink-install
source install/setup.bash
chmod +x ./scripts/*.sh        # if a Windows-side checkout dropped the executable bit
```

Each demo opens one `terminator` window (needs `terminator` and an X server; WSLg on Windows 11 provides one) with the simulation, Gazebo, RViz and live status panes:

```bash
./scripts/start_course_demo.sh vlm      # road signs (default mode; needs the VLM venv below)
./scripts/start_course_demo.sh aeb      # depth AEB at the roadblock
./scripts/start_course_demo.sh lidar    # lidar AEB at the roadblock
./scripts/start_course_demo.sh acc      # lidar ACC behind a lead truck
./scripts/start_course_demo.sh overtake # pass a slow truck through the left lane (long straight)
./scripts/start_course_demo.sh -h       # every mode, pane and option
```

Close the window (or Ctrl-C in pane 2) to stop everything.

| Pane | vlm | aeb / lidar | acc | overtake |
| --- | --- | --- | --- | --- |
| 1 | VLM nodes | the fixed target speed | spawns and drives the lead truck, then the cruise speed | same, a slower truck |
| 2 | the simulation stack | the simulation stack | the simulation stack | the simulation stack |
| 3 | sign and maneuver narrative | AEB state changes | ACC: gap, lead speed, speed limit, AEB state | overtake state, path offset, truck, free left lane, speed limit |
| 4 | speed setpoint and raw sign reads | who controls the car, and its command | who controls the car, and its command | who controls the car, and its command |
| 5 | topic rates | topic rates | topic rates | topic rates |
| 6 | shell with handy commands | shell with handy commands | shell with handy commands | shell with handy commands |

Common options (environment variables):

```bash
DEMO_WORLD=urban_tight ./scripts/start_course_demo.sh vlm                     # another world
DEMO_WORLD=urban_course_roadblock_oncoming ./scripts/start_course_demo.sh aeb  # barrier in the oncoming lane: must not brake
DEMO_SPEED=2.0 ./scripts/start_course_demo.sh aeb                             # lower the target speed (default: planner speed)
STACK_NOWAIT=1 ./scripts/start_course_demo.sh vlm                             # don't wait for Qwen to load
DEMO_LEAD_PROFILE=0:2.0,20:2.0,21:0.0,30:0.0,32:2.0 ./scripts/start_course_demo.sh acc   # lead stops, then goes again
DEMO_LEAD_S=40 ./scripts/start_course_demo.sh acc                             # lead starts further ahead
DEMO_LEAD=0 ./scripts/start_course_demo.sh acc                                # no lead: the car just cruises
DEMO_LEAD_PROFILE=0:2.5 ./scripts/start_course_demo.sh overtake               # truck too fast to pass: followed
DEMO_GZ_GL=software ./scripts/start_course_demo.sh lidar                      # Gazebo rendering on the CPU
DEMO_RVIZ=false ./scripts/start_course_demo.sh aeb                            # no RViz
```

**Rendering.** Every demo renders Gazebo on the GPU (Mesa d3d12 under WSLg), which roughly halves Gazebo's CPU load; `DEMO_GZ_GL=software` renders on the CPU instead.
Headless laps and scenario runs stay on software rendering, because the recorded baselines they are compared against are software.
If Gazebo's window fails to start (`[QT] Failed to create OpenGL context`), close the demo and start it again.

**The VLM mode** needs a Python venv with `torch`, `transformers` and `bitsandbytes` (default `~/venvs/vlm_robot`, override with `VLM_VENV`) and, in practice, a CUDA GPU; the demo waits for Qwen to load (about 2-3 minutes) before starting the simulation.

### Without the demo window

```bash
ros2 launch robot_bringup av_stack.launch.py                                   # aeb
ros2 launch robot_bringup av_stack.launch.py aeb:=false                        # vlm (start the VLM nodes separately)
ros2 launch robot_bringup av_stack.launch.py aeb_sensor:=lidar                 # lidar
ros2 launch robot_bringup av_stack.launch.py aeb_sensor:=lidar acc:=true       # acc
ros2 launch robot_bringup av_stack.launch.py aeb_sensor:=lidar acc:=true overtake:=true world:=urban_straight   # overtake
ros2 topic pub -r 10 /maneuver/target_speed std_msgs/msg/Float64 '{data: 8.0}' # nothing moves without a target speed
```

Add `world:=...`, `rviz:=false` or `gz_gl:=gpu` as needed; the launch file's docstring lists every argument.

### Headless tests

```bash
./scripts/run_headless_lap.sh novlm my_lap 240 && ./scripts/analyze_av_lap.sh latest --plots   # one recorded lap
./scripts/run_aeb_scenario.sh inlane 2.0                     # one AEB scenario (depth); AEB_SENSOR=lidar for lidar
./scripts/run_acc_scenario.sh follow 3.0                     # one ACC scenario behind the lead truck
./scripts/run_overtake_scenario.sh pass_1_0                  # one overtake scenario (a 1 m/s truck on urban_straight)
```

Each writes its recording, metrics and plots under `data/`; the script headers list the available scenarios.

## Packages

| Package | Role |
| --- | --- |
| `sedan_description` | the sedan model: Ackermann steering, RGB-D camera, optional front lidar |
| `urban_gazebo` | generated road worlds: lanes, signs, street furniture |
| `robot_bringup` | launch files, Gazebo bridges, RViz config |
| `av_perception_cpp` | lane detection (`lane_node`) |
| `av_behavior_cpp` | local planner and MPC tracker |
| `robotcar_localization` | EKF fusing wheel odometry and IMU |
| `av_common_cpp` | shared C++ geometry, projection and point-cloud code |
| `vlm_planner_py` | VLM sign reading and sign-to-speed logic (runs in the torch venv) |
| `av_safety_cpp` | AEB (`aeb_node`) |
| `av_control_cpp` | control arbiter, the single publisher of `/cmd_vel` when AEB runs |
| `av_planning_coordinator` | merges speed limits from several features into the plan (acc and overtake modes) |
| `av_features_cpp` | lidar adaptive cruise control (`acc_node`) |
| `av_overtake_cpp` | overtaking through the left lane (`overtake_manager`) and its camera view (`overtake_monitor`) |
| `av_feature_msgs` | feature messages (`AebStatus`, `VelocityConstraint`, `OvertakeStatus`) |

## Roadmap

Ongoing: finishing and validating ACC and overtaking (on curved roads too), further MPC, perception and VLM tuning, more speed features on the coordinator (stop line, traffic light), a more realistic lidar model, and more road-world variety.
