#!/usr/bin/env bash
# Car WiFi on the iptime AP (UNICORN_RACING_5G), car network 192.168.70.0/24 with the laptop as gateway / DNS / NAT.
#   sudo bash ~/migrate/car_wifi_70.sh [IP] [--up]
#   IP    this car's fixed address (default 192.168.70.14)
#   --up  switch to UNICORN_RACING_5G now (the current WiFi, e.g. hmcl_5G, drops: ssh over it ends)
# Without --up the car changes over at its next WiFi (re)connect / boot: UNICORN_RACING_5G gets priority 10, hmcl_5G stays 0.
set -u
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
IP=192.168.70.14; UP=0
for a in "$@"; do case "$a" in --up) UP=1 ;; *) IP="$a" ;; esac; done
C=UNICORN_RACING_5G
nmcli -t -f NAME con show | grep -qx "$C" || { echo "no connection '$C' on this car"; exit 1; }
B=/root/unicorn_migrate_backup/$(date +%Y%m%d_%H%M%S); mkdir -p "$B"
cp -a /etc/NetworkManager/system-connections/"$C"*.nmconnection "$B/" 2>/dev/null && echo "backup -> $B"
nmcli con modify "$C" ipv4.method manual ipv4.addresses "$IP/24" ipv4.gateway 192.168.70.1 ipv4.dns 192.168.70.1 \
      ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 10
nmcli -g connection.id,ipv4.method,ipv4.addresses,ipv4.gateway,ipv4.dns,connection.autoconnect-priority con show "$C" | tr '\n' ' '; echo
if [ $UP = 1 ]; then echo "switching to $C now ..."; nmcli con up "$C"; fi
