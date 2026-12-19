#!/usr/bin/env bash
# Runs ON one arm PC (START_FINALS.sh opens it in a window, over ssh for the other PCs):
# starts this PC's cameras + arm driver from finals/arm/competition, then the arm program through
# arm_agent.py (it waits for the mobile robot instead of your Enter).
FINALS="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
COMP="$FINALS/arm/competition"
HOST="$(hostname -s)"
source /opt/ros/humble/setup.bash
[ -f "$HOME/Desktop/student/install/setup.bash" ] && source "$HOME/Desktop/student/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
cd "$COMP" || { echo "no $COMP - run finals/INSTALL.sh first"; read -r _; exit 1; }
mkdir -p logs
printf '\033]0;%s arm (finals)\007' "$HOST"
echo "==================== $HOST  (finals) ===================="
if pgrep -f "competition/launch/vision.launch.py" >/dev/null; then
  echo "[$HOST] cameras already running"
else
  SHOW=false; [ -n "$DISPLAY" ] && SHOW=true
  setsid nohup ros2 launch "$COMP/launch/vision.launch.py" show_windows:=$SHOW \
      > "logs/vision_$HOST.log" 2>&1 < /dev/null &
  echo "[$HOST] cameras + detector started (log $COMP/logs/vision_$HOST.log)"
fi
if pgrep -f "competition/launch/arm.launch.py" >/dev/null; then
  echo "[$HOST] arm driver already running"
else
  setsid nohup ros2 launch "$COMP/launch/arm.launch.py" > "logs/arm_$HOST.log" 2>&1 < /dev/null &
  echo "[$HOST] arm driver started (log $COMP/logs/arm_$HOST.log)"
fi
DELAY="$(python3 -c "import json;print(json.load(open('$FINALS/link/finals.json')).get('done_delay_s',1.0))")"
exec python3 "$FINALS/link/arm_agent.py" --keep-open --done-delay "$DELAY" -- \
     python3 "$COMP/scripts/stack_blocks.py" --go --wait-ready "$@"
