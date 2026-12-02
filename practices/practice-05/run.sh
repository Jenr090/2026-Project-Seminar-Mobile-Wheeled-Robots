#!/usr/bin/env bash
set -eo pipefail
pkg=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
cd "$HOME/practices_ws"
colcon build --packages-select slam12
source install/setup.bash
python3 -c 'import rosbag2_py, nbclient, nbformat, ipykernel, matplotlib, pandas, PIL, yaml'
domain=40
for run in clean low high tuned; do
    domain=$((domain + 1))
    export ROS_DOMAIN_ID=$domain
    out="$pkg/bags/$run"
    if [[ -f "$out/metadata.yaml" && -f "$out/motion.txt" ]]; then
        echo "Использую готовую запись $run"
        continue
    fi
    launch_status=0
    ros2 launch slam12 experiment.launch.py run:="$run" bags:="$pkg/bags" use_rviz:="${RVIZ:-true}" || launch_status=$?
    if [[ ! -f "$out/metadata.yaml" || ! -f "$out/motion.txt" ]]; then
        echo "Неполный заезд $run (код launch: $launch_status). Проверь журнал и перенеси папку $out перед повтором." >&2
        exit 1
    fi
done
python3 "$pkg/analysis/execute.py"
