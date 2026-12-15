#!/bin/bash
set -e
rc=/root/.bashrc
for path in /opt/ros/humble/setup.bash /home/jiwon/two-wheel-balancing-robot-ai/install/setup.bash; do
    test -r "$path" || { echo "Missing $path"; exit 1; }
done
tmp=$(mktemp)
trap 'rm -f "$tmp"' EXIT
if [[ -f "$rc" ]]; then
    awk '$0 != "source /opt/ros/humble/setup.bash" &&
         $0 != "source /home/jiwon/two-wheel-balancing-robot-ai/install/setup.bash" &&
         $0 != "export ROS_DOMAIN_ID=42" &&
         $0 != "export ROS_LOCALHOST_ONLY=1" &&
         $0 != "# ROS 2 Humble (balance_robot)"' "$rc" > "$tmp"
fi
cat >> "$tmp" <<'ROS'
# ROS 2 Humble (balance_robot)
source /opt/ros/humble/setup.bash
source /home/jiwon/two-wheel-balancing-robot-ai/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ROS
bash -n "$tmp"
if ! cmp -s "$rc" "$tmp"; then
    if [[ -f "$rc" ]]; then cp -p "$rc" "$rc.bak.$(date +%Y%m%d-%H%M%S)"; fi
    cat "$tmp" > "$rc"
fi
tail -5 "$rc"
