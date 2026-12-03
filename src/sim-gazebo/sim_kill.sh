#!/usr/bin/env bash
# Stop every simulator process of this user: ROS nodes, ros2 commands, gz sim and the remote-view bridge running with ROS_DOMAIN_ID=67 (the
# simulator domain, see sim_env.sh), i.e. bringup, the controllers and the runners. Shells, rviz2 and this script's ancestors are kept. Usage: sim_kill.sh [--dry-run] [--rviz]
domain=67
dry=0
rviz=0
for arg in "$@"; do
  case "$arg" in
    --dry-run) dry=1 ;;
    --rviz) rviz=1 ;;
    *) echo "usage: $0 [--dry-run] [--rviz]" >&2; exit 2 ;;
  esac
done

keep=" $$ "
pid=$$
while [ "$pid" -gt 1 ]; do
  pid=$(awk '{print $4}' "/proc/$pid/stat" 2>/dev/null) || break
  keep+="$pid "
done

targets=()
for dir in /proc/[0-9]*; do
  pid=${dir#/proc/}
  [[ "$keep" == *" $pid "* ]] && continue
  [ -O "$dir" ] || continue
  { tr '\0' '\n' < "$dir/environ" | grep -qx "ROS_DOMAIN_ID=$domain"; } 2>/dev/null || continue
  name=$(cut -d' ' -f1 < "$dir/comm" 2>/dev/null)
  case "$name" in bash|zsh|sh|fish|tmux*|screen|sshd|login|su|sudo) continue ;; esac
  cmd=$(tr '\0' ' ' < "$dir/cmdline" 2>/dev/null)
  case "$cmd" in *--ros-args*|*"gz sim"*|*"ros2 "*|*unicorn_gz_bringup*|*unicorn_mppi*|*unicorn_identification*|*"unicorn_bridge.py --car 67 "*) ;; *) continue ;; esac
  [ "$rviz" = 0 ] && [ "$name" = rviz2 ] && continue
  targets+=("$pid")
done

if [ ${#targets[@]} -eq 0 ]; then
  echo "no simulator processes"
  exit 0
fi
for pid in "${targets[@]}"; do
  echo "$pid $(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null | cut -c1-110)"
done
[ "$dry" = 1 ] && exit 0

kill -INT "${targets[@]}" 2>/dev/null
for _ in 1 2 3 4 5 6 7 8 9 10; do
  sleep 0.5
  left=()
  for pid in "${targets[@]}"; do [ -d "/proc/$pid" ] && left+=("$pid"); done
  [ ${#left[@]} -eq 0 ] && break
done
if [ ${#left[@]} -gt 0 ]; then
  kill -TERM "${left[@]}" 2>/dev/null
  sleep 2
  for pid in "${left[@]}"; do [ -d "/proc/$pid" ] && kill -KILL "$pid" 2>/dev/null; done
fi
echo "stopped ${#targets[@]} process(es)"
