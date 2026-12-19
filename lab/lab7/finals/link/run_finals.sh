#!/usr/bin/env bash
# Finals: 3 arms + the mobile robot from ONE computer.
#   bash run_finals.sh start      one window per arm station + one window for the mobile robot
#   bash run_finals.sh stop       stop the robot (safe stop) and everything on the arm PCs
#   bash run_finals.sh status
#   ONLY="station-a" bash run_finals.sh start-arms     only some arm windows (testing)
#   bash run_finals.sh start-robot [run.py options]          only the mobile robot window
FINALS="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
CFG="$FINALS/link/finals.json"
MODE="${1:-status}"; shift
ME="$(hostname -s)"
USER_NAME="$(python3 -c "import json;print(json.load(open('$CFG'))['user'])")"
STATIONS="$(python3 -c "import json;d=json.load(open('$CFG'));print(' '.join('%s:%s:%s'%(k,v['host'],v['ip']) for k,v in sorted(d['stations'].items())))")"
DELAY="$(python3 -c "import json;print(json.load(open('$CFG')).get('mobile_start_delay_s',3))")"

selected() { [ -z "$ONLY" ] && return 0; for o in $ONLY; do [ "$o" = "$1" ] && return 0; done; return 1; }
window() {   # window <title> <command>
  if command -v gnome-terminal >/dev/null; then gnome-terminal --title="$1" -- bash -c "$2" &
  elif command -v xterm >/dev/null; then xterm -T "$1" -geometry 120x32 -e bash -c "$2" &
  else echo "!! no gnome-terminal/xterm: open a terminal and run:  $2"; fi
}
on_host() {  # on_host <host> <ip> <command>
  if [ "$1" = "$ME" ]; then bash -c "$3"; else ssh -o BatchMode=yes -o ConnectTimeout=8 "$USER_NAME@$2" "$3"; fi
}
start_arms() {
  for s in $STATIONS; do
    IFS=: read -r st h ip <<< "$s"; selected "$h" || continue
    if [ "$h" = "$ME" ]; then cmd="bash '$FINALS/link/arm_station.sh'"
    else cmd="ssh -t $USER_NAME@$ip \"bash '$FINALS/link/arm_station.sh'\""; fi
    window "$st: $h arm" "$cmd || { echo; echo '[$h] could not start (network / ssh?) - Enter closes'; read -r _; }"
    sleep 1
  done
}
start_robot() {
  local command
  printf -v command '%q ' python3 "$FINALS/link/mobile_agent.py" --keep-open "$@"
  window "mobile robot" "$command"
}
case "$MODE" in
  start)
    # Check the exact controller and site configuration before starting any windows.
    python3 -B "$FINALS/mobile/run.py" --local || { echo "Mobile validation failed. No windows started."; exit 2; }
    if [ "$#" -eq 0 ]; then
      mapfile -t opts < <(python3 -c 'import json,sys; print(*json.load(open(sys.argv[1])).get("mobile_args",["--survey"]),sep="\n")' "$CFG")
      [ -n "${opts[0]}" ] || { echo "Check mobile_args in $CFG"; exit 2; }
      set -- "${opts[@]}"
    fi
    case " $* " in
      *" --from "*|*" --from-station "*|*" --from="*|*" --from-station="*|*" --wait-go "*|*" --simulate-robot "*) ;;
      *" --survey "*) set -- "$@" --wait-go ;;
    esac
    start_arms
    start_robot "$@"
    echo "Wait for MOBILE READY in the mobile robot window. Confirm the course and stations, then press ENTER there."
    echo
    echo "Windows: one per arm station + 'mobile robot'. Arms build their towers and wait. After GO the robot drives"
    echo "A -> B -> C -> finish; at each station the arm drops the blocks and sends the robot on by itself."
    echo "Stop:  bash $FINALS/STOP_FINALS.sh   (or Ctrl+C in the mobile robot window = safe robot stop)"
    ;;
  start-arms)  start_arms ;;
  start-robot) start_robot "$@" ;;
  stop)
    pkill -INT -f "link/mobile_agent.py" 2>/dev/null && echo "[robot] stop sent (robot stops safely)"
    sleep 2
    for s in $STATIONS; do
      IFS=: read -r st h ip <<< "$s"; selected "$h" || continue
      on_host "$h" "$ip" "pkill -INT -f 'scripts/stack_blocks.py'; pkill -INT -f 'competition/launch/vision.launch.py';
        pkill -INT -f 'competition/launch/arm.launch.py'; sleep 4; pkill -f 'link/arm_agent.py';
        pkill -f 'scripts/cube_detector_node.py'; pkill -f v4l2_camera_node; pkill -f apriltag_node; pkill -f rectify_node;
        echo '[$h] stopped'"
    done
    ;;
  status)
    pgrep -af "link/mobile_agent.py|run.py --survey" | sed 's/^/   robot: /' || echo "   robot: not running"
    for s in $STATIONS; do
      IFS=: read -r st h ip <<< "$s"; selected "$h" || continue
      echo "[$st $h] $(on_host "$h" "$ip" "python3 '$FINALS/link/signal_station.py' status" 2>&1 | tail -1)"
    done
    ;;
  *) echo "usage: run_finals.sh start|stop|status|start-arms|start-robot" ;;
esac
