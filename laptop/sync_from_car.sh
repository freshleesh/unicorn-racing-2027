#!/usr/bin/env bash
# Switch Wi-Fi to the car network, copy the GLIM CPU images and Cartographer map,
# then always switch back to the internet network.
#   setsid nohup bash laptop/sync_from_car.sh >/dev/null 2>&1 &
# Progress and result: ~/bags/mapping/sync_from_car.log
CAR_WIFI=UNICORN_RACING_5G
HOME_WIFI=WUNIST_AAA_5G
CAR=nuc4@192.168.70.14
MAP=map_1109_1849
LIMIT_SEC=2400     # give up and return to the internet after 40 min
IMAGES="koide3/glim_ros2:jazzy glim_tools:jazzy"
SSH="ssh -o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=15 -o ServerAliveCountMax=8"

copy_all() {
  set -o pipefail
  for i in $(seq 1 30); do
    $SSH -n "$CAR" true 2>/dev/null && break
    [ "$i" = 30 ] && { echo "ERROR: car not reachable over SSH"; return 2; }
    sleep 2
  done
  echo "[$(date +%T)] car reachable"

  mkdir -p "$HOME/unicorn_maps"
  scp -q -r -o BatchMode=yes "$CAR:unicorn_ws/maps/$MAP" "$HOME/unicorn_maps/" || return 3
  scp -q -o BatchMode=yes "$CAR:/tmp/claude-carto.out" "$HOME/unicorn_maps/$MAP/carto_run.out" || true
  echo "[$(date +%T)] Cartographer map copied"

  $SSH -n "$CAR" "docker save $IMAGES 2>/dev/null || sg docker -c 'docker save $IMAGES'" \
    | sg docker -c 'docker load' || return 4
  echo "[$(date +%T)] images loaded"
}

if [ "$1" = "--copy" ]; then copy_all; exit $?; fi

LOG="$HOME/bags/mapping/sync_from_car.log"
mkdir -p "$(dirname "$LOG")"
exec >"$LOG" 2>&1

back_online() {
  trap - EXIT INT TERM HUP
  for i in 1 2 3 4 5; do
    nmcli con up "$HOME_WIFI" && { echo "[$(date +%T)] back on $HOME_WIFI"; return 0; }
    sleep 5
  done
  echo "ERROR: could not switch back to $HOME_WIFI"
}
trap back_online EXIT
trap 'exit 130' INT TERM HUP

echo "[$(date +%T)] switching to $CAR_WIFI"
nmcli con up "$CAR_WIFI" || { echo "ERROR: could not join $CAR_WIFI"; echo "RESULT=FAILED"; exit 1; }

timeout "$LIMIT_SEC" bash "$(readlink -f "$0")" --copy
rc=$?
if [ "$rc" = 0 ]; then echo "RESULT=OK"; else echo "RESULT=FAILED rc=$rc"; fi
exit "$rc"
