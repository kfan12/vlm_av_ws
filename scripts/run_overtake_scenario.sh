#!/bin/bash
# ---------------------------------------------------------------------------
# run_overtake_scenario.sh ROW [SET_SPEED] [LABEL]
#
# One recorded overtake scenario in the acc setup with overtaking
# (lidar AEB + arbiter + ACC + trajectory_coordinator + overtake_manager),
# headless, on urban_straight (one 320 m straight, read as two lanes in one
# direction), with a driven lead truck (tools/avkit/lead_vehicle.py) in the
# right lane.
#   ROW  pass_1_0      truck at s=25, 1.0 m/s: overtaken
#        pass_1_5      truck at s=25, 1.5 m/s: overtaken
#        too_fast      truck at s=25, 2.5 m/s: followed, never overtaken
#        left_blocked  truck at s=25, 1.0 m/s, a box in the left lane at s=55:
#                      no pull-out while the box is within the needed distance
#        speeds_up     truck 1.0 m/s, then +0.6 m/s once the ego is in PASS (unseen beside it)
#        early_speedup truck 1.0 m/s, then 2.8 m/s once the ego is in PULL_OUT: abort
#        truck_stops   truck 1.0 m/s, then stops once the ego is in PASS
#   SET_SPEED  cruise target, /maneuver/target_speed (default 3.0, the MPC cap)
#   LABEL      session label (default ot_ROW_SET_SPEEDmps)
# Writes data/aeb_scenarios/<stamp>_<LABEL>/ with overtake_metrics.json
# (+ overtake.png) and acc_metrics.json. Logs: log/overtake_scenario/<LABEL>/.
# Env: DUR (recording seconds, wall; default per row), OVERTAKE_CONFIG
# (overtake_manager params yaml; default the package's), WORLD (default
# urban_straight).
# Kills any running sim/stack first and at the end.
# ---------------------------------------------------------------------------
ROW=${1:?usage: run_overtake_scenario.sh ROW [SET_SPEED] [LABEL]}
V=${2:-3.0}
LABEL=${3:-ot_${ROW}_${V}mps}
WS="${VLM_AV_WS:-$HOME/vlm_av_ws}"
LOG="$WS/log/overtake_scenario/$LABEL"
mkdir -p "$LOG"
export PYTHONNOUSERSITE=1 AEB_SENSOR=lidar STACK_ARGS="acc:=true overtake:=true"
[ -n "$OVERTAKE_CONFIG" ] && STACK_ARGS="$STACK_ARGS overtake_config:=$OVERTAKE_CONFIG"
export REQUIRED_NODES="av_features_cpp/acc_node trajectory_coordinator_node constraint_from_maneuver_node av_overtake_cpp/overtake_manager"
WORLD=${WORLD:-urban_straight}
# no `set -u`: the ROS 2 setup scripts reference unbound vars
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
source "$WS/scripts/_av_stack_common.sh"
cd "$WS" || exit 1

SWITCH=""; ON_STATE=""; BOX_S=""
case "$ROW" in
    pass_1_0)      LEAD_S=25; PROFILE="0:1.0";                                   ROW_DUR=110 ;;
    pass_1_5)      LEAD_S=25; PROFILE="0:1.5";                                   ROW_DUR=130 ;;
    too_fast)      LEAD_S=25; PROFILE="0:2.5";                                   ROW_DUR=80 ;;
    left_blocked)  LEAD_S=25; PROFILE="0:1.0"; BOX_S=55;                         ROW_DUR=140 ;;
    speeds_up)     LEAD_S=25; PROFILE="0:1.0"; SWITCH="0:1.0,2:1.6"; ON_STATE=PASS;     ROW_DUR=120 ;;
    early_speedup) LEAD_S=25; PROFILE="0:1.0"; SWITCH="0:1.0,6:2.8"; ON_STATE=PULL_OUT; ROW_DUR=110 ;;
    truck_stops)   LEAD_S=25; PROFILE="0:1.0"; SWITCH="0:1.0,2:0.0"; ON_STATE=PASS;     ROW_DUR=110 ;;
    *) echo "unknown ROW $ROW"; exit 2 ;;
esac
DUR=${DUR:-$ROW_DUR}

sim_lock   # exit 75 when another simulator run holds the lock
av_cleanup
av_launch "$WORLD" || exit 1

# the lead's own bridge: its velocity command in, its ground-truth odometry out
ros2 run ros_gz_bridge parameter_bridge \
    "/model/lead_vehicle/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist" \
    "/model/lead_vehicle/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry" \
    --ros-args -r /model/lead_vehicle/cmd_vel:=/lead/cmd_vel \
    -r /model/lead_vehicle/odometry:=/lead/odom_truth > "$LOG/lead_bridge.log" 2>&1 &

OBST_ARGS=()
if [ -n "$BOX_S" ]; then
    # a static box centred in the left lane (lateral +1.75 = left of the centerline)
    "$WS/scripts/spawn_aeb_obstacle.sh" --s "$BOX_S" --lateral 1.75 --name ot_left_box \
        > "$LOG/box.log" 2>&1 || { echo "box spawn failed"; cat "$LOG/box.log"; av_cleanup; exit 1; }
    OBST_ARGS=(--obstacle ot_left_box)
fi

"$WS/scripts/record_aeb_scenario.sh" --label "$LABEL" --duration "$DUR" --world "$WORLD" \
    --target-speed "$V" "${OBST_ARGS[@]}" > "$LOG/rec.log" 2>&1 &
REC=$!
sleep 3
kill -0 "$REC" 2>/dev/null || { echo "recorder died:"; cat "$LOG/rec.log"; av_cleanup; exit 1; }

DRIVE_ARGS=(--profile "$PROFILE" --world "$WORLD")
[ -n "$SWITCH" ] && DRIVE_ARGS+=(--switch-profile "$SWITCH" --switch-on-state "$ON_STATE")
# the driver first: it waits for the lead's odometry and starts the profile on
# the first message, so the lead moves as soon as it exists
python3 tools/avkit/lead_vehicle.py drive "${DRIVE_ARGS[@]}" \
    --ros-args -p use_sim_time:=true > "$LOG/lead_driver.log" 2>&1 &
python3 tools/avkit/lead_vehicle.py spawn --s "$LEAD_S" --world "$WORLD" || {
    echo "lead spawn failed"; av_cleanup; exit 1; }
sleep 2
ros2 topic pub -r 10 /maneuver/target_speed std_msgs/msg/Float64 "{data: $V}" > /dev/null 2>&1 &

wait "$REC"
pgrep -f 'lead_vehicle.py drive' > /dev/null || \
    echo "INVALID RUN: lead driver died before the recording ended (see $LOG/lead_driver.log)"
cat "$LOG/rec.log"
av_check_recording "$LOG/rec.log"
# the counts print as a dict, so a stream may end in "," or "}"
grep -Eq "'lead_truth': 0[,}]" "$LOG/rec.log" && echo "INVALID RUN: no lead odometry (lead bridge? see $LOG/lead_bridge.log)"
grep -Eq "'acc_state': 0[,}]" "$LOG/rec.log" && echo "INVALID RUN: no /feature/acc/state (acc_node died? see $LOG/stack.log)"
grep -Eq "'overtake': 0[,}]" "$LOG/rec.log" && echo "INVALID RUN: no /overtake/status (overtake_manager died? see $LOG/stack.log)"
if [ -n "$SWITCH" ] && ! grep -q 'switching to --switch-profile' "$LOG/lead_driver.log"; then
    echo "NOTE: the follower never reached $ON_STATE, so the truck never switched profile"
fi
grep -E "overtake_manager.*->" "$LOG/stack.log" | sed 's/.*\] //' > "$LOG/overtake_states.log"
cat "$LOG/overtake_states.log"
av_cleanup
python3 tools/avkit/analyze_acc_run.py latest > "$LOG/acc_metrics.json" 2>&1
python3 tools/avkit/analyze_overtake_run.py latest --plots | tee "$LOG/overtake_metrics.json"
