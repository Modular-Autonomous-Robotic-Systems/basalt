#!/usr/bin/env bash
# Replays one ROS 2 bag several times through several builds of the slam
# package and writes a manifest of the resulting log directories, which
# compare_variants.py turns into the comparison table.
#
# Usage, inside nrt_container on the host:
#   run_replay_comparison.sh <bag> <runs> <label>=<install_space>[:<config>] ...
# for example
#   run_replay_comparison.sh /ws/data/telemetry_72 5 \
#       master=/ws/scratch/master/install \
#       wt=/ws/scratch/wt/install \
#       proposed=/ws/scratch/proposed/install
# Each install space is a colcon install of the slam package built from that
# variant's tree (see /ws/skills/cpp-syntax-check-tooling.md, "Full builds,
# unit tests and replays"). The configuration defaults to the variant's own
# share/slam copy of sitl_config_vo.json, else to the working tree's.
#
# Runs are sequential so that the timing statistics are not shared between
# replays. Each run uses its own ROS_DOMAIN_ID and is stopped by SIGINT after
# the bag's duration plus a margin, so that the logger flushes.
set -u

BAG=${1:?bag path}
RUNS=${2:?runs per variant}
shift 2
OUT=${OUT:-/ws/logs/slam_compare/$(date +%Y-%m-%d_%H-%M-%S)}
MARGIN_S=${MARGIN_S:-40}
LOG_ROOT=/ws/logs/slam
mkdir -p "$OUT"
MANIFEST="$OUT/runs.csv"
echo "label,run,log_dir" > "$MANIFEST"

DURATION_S=$(python3 - "$BAG/metadata.yaml" <<'EOF'
import re, sys
txt = open(sys.argv[1]).read()
m = re.search(r"duration:\s*\n\s*nanoseconds:\s*(\d+)", txt)
print(int(int(m.group(1)) / 1e9) if m else 300)
EOF
)
TIMEOUT_S=$((DURATION_S + MARGIN_S))
echo "bag $BAG, $DURATION_S s, timeout $TIMEOUT_S s, $RUNS runs per variant, output $OUT"

DOMAIN=60
for spec in "$@"; do
    LABEL=${spec%%=*}
    REST=${spec#*=}
    INSTALL=${REST%%:*}
    CONFIG=""
    [[ "$REST" == *:* ]] && CONFIG=${REST#*:}
    if [ -z "$CONFIG" ]; then
        CONFIG="$INSTALL/slam/share/slam/ext/basalt/data/sitl_config_vo.json"
        [ -f "$CONFIG" ] || CONFIG=/ws/ros_ws/src/slam/ext/basalt/data/sitl_config_vo.json
    fi
    for i in $(seq 1 "$RUNS"); do
        DOMAIN=$((DOMAIN + 1))
        BEFORE=$(ls "$LOG_ROOT")
        PIDS_BEFORE=" $(pgrep -f basalt_slam_node | tr '\n' ' ') "
        echo "== $LABEL run $i, domain $DOMAIN, config $CONFIG"
        (
            # ROS's setup scripts read unset variables.
            set +u
            source /opt/ros/humble/setup.bash
            source /ws/ardu_ws/install/setup.bash
            source /ws/ros_ws/install/setup.bash
            source "$INSTALL/local_setup.bash"
            export ROS_DOMAIN_ID=$DOMAIN
            timeout -s INT "$TIMEOUT_S" ros2 launch controllers \
                basalt_slam_test_recorded.launch.py \
                log-level:=INFO \
                ap_status_topic_name:=/ap/status \
                camera-topic:=/airsim_node/Copter/front_center_Scene/image \
                compressed_input_topic:=/unused_in_this_replay/compressed \
                calibration-file-path:=/ws/ros_ws/src/slam/ext/basalt/data/sitl_calib.json \
                configuration-file-path:="$CONFIG" \
                slam-type:=VISLAM \
                use-visualisation:=False \
                imu-topic:=/ap/imu/experimental/data \
                bag-path:="$BAG"
        ) > "$OUT/${LABEL}_${i}.log" 2>&1
        # Only a node this run started is stopped, never one of a live stack.
        for p in $(pgrep -f basalt_slam_node); do
            [[ "$PIDS_BEFORE" == *" $p "* ]] || kill -INT "$p" 2>/dev/null
        done
        sleep 5
        NEW=$(comm -13 <(echo "$BEFORE") <(ls "$LOG_ROOT") | tail -1)
        if [ -n "$NEW" ]; then
            echo "$LABEL,$i,$LOG_ROOT/$NEW" >> "$MANIFEST"
        else
            echo "   no log directory created, see $OUT/${LABEL}_${i}.log"
        fi
    done
done

python3 "$(dirname "$0")/compare_variants.py" --manifest "$MANIFEST" \
    --out "$OUT/table.md" --per-run "$OUT/per_run.csv"
echo "table $OUT/table.md, per run $OUT/per_run.csv"
