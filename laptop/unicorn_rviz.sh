#!/usr/bin/env bash
# UNICORN control station: RViz with the System / DriveCmd panels (car WiFi side ROS_DOMAIN_ID 15 = unicorn_bridge; car-internal 14 is localhost-only).
# Desktop entry: ~/.local/share/applications/unicorn-rviz.desktop
# RViz "File > Save Config" writes the layout back to laptop/unicorn.rviz.
# On start it asks for the car IP (pre-filled with the last one, laptop/car_ip) and applies it with set_car_ip.sh
# (DDS peers, ssh unicorn-car). Skip the dialog:  unicorn_rviz.sh --no-ask   or   UNICORN_CAR_IP=1.2.3.4 unicorn_rviz.sh
D="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ask=1
if [ "${1:-}" = "--no-ask" ]; then ask=0; shift; fi
cur="${UNICORN_CAR_IP:-$(cat "$D/car_ip" 2>/dev/null)}"
if [ -n "${UNICORN_CAR_IP:-}" ]; then ask=0; fi
if [ $ask -eq 1 ] && command -v zenity >/dev/null && [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
  while true; do
    ip="$(zenity --entry --title="UNICORN RViz" --text="Car IP (nuc4)" --entry-text="$cur" --width=320 2>/dev/null)" || exit 0   # Cancel = quit
    out="$("$D/set_car_ip.sh" "$ip" 2>&1)"; rc=$?
    if [ $rc -eq 0 ]; then break; fi
    if [ $rc -eq 2 ]; then
      zenity --question --title="UNICORN RViz" --width=360 --text="$out\n\nThe car does not answer. Start RViz anyway?" 2>/dev/null && break
    else
      zenity --error --title="UNICORN RViz" --width=360 --text="$out" 2>/dev/null
    fi
    cur="$ip"
  done
else
  "$D/set_car_ip.sh" ${cur:+"$cur"}
fi
source "$D/unicorn_laptop.sh"
mkdir -p "$HOME/.ros/log"
exec rviz2 -d "$D/unicorn.rviz" "$@" 2>&1 | tee "$HOME/.ros/log/unicorn_rviz.log"
