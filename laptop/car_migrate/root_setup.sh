#!/usr/bin/env bash
# nuc14 = new UNICORN car computer. Root part of the nuc4 -> nuc14 move (everything else runs as nuc14).
# Run once:   sudo bash ~/migrate/root_setup.sh
# Safe to run again. Every file it replaces is copied to /root/unicorn_migrate_backup/ first.
#
#  1. udev rules           /dev/IMU (MicroStrain), /dev/VESC, 27b8:01ed (blink(1)) - same as nuc4
#  2. sysctl               net.core.rmem_max / wmem_max = 25 MiB (DDS socket buffers, as nuc4)
#  3. NetworkManager       soslab_gl5   : enp86s0 10.110.1.3/24 (GL-5), autoconnect
#                          livox_usb_eth: enxc84d44290079 (the USB-Ethernet adapter moved from nuc4) 192.168.0.2/24 + 192.168.1.5/24
#                          the existing nuc14 profile 'lidar' (enp86s0 192.168.1.102/24) is kept but set to autoconnect=no
#  4. linger for nuc14     user services (unicorn-manager, unicorn-bridge) run without a login, as on nuc4
#  5. apt                  htop iw (diagnostic tools nuc4 has)
set -u
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
U=nuc14
B=/root/unicorn_migrate_backup/$(date +%Y%m%d_%H%M%S); mkdir -p "$B"
say() { echo; echo "=== $*"; }
put() {  # put <path> <content>
  if [ -f "$1" ] && [ "$(cat "$1")" = "$2" ]; then echo "unchanged  $1"; return; fi
  [ -f "$1" ] && cp -a "$1" "$B/" && echo "backup     $1 -> $B/"
  printf '%s\n' "$2" > "$1"; chmod 644 "$1"; echo "written    $1"
}

say "1. udev rules"
put /etc/udev/rules.d/99-imu.rules  'SUBSYSTEM=="tty", ATTRS{manufacturer}=="Lord Microstrain", SYMLINK+="IMU", MODE="0666"'
put /etc/udev/rules.d/99-vesc.rules 'SUBSYSTEM=="tty", ATTRS{manufacturer}=="STMicroelectronics", SYMLINK+="VESC", MODE="0666"'
put /etc/udev/rules.d/99-blinkmk3.rules 'SUBSYSTEM=="usb", ATTRS{idVendor}=="27b8", ATTRS{idProduct}=="01ed", MODE="0666", GROUP="plugdev"'
udevadm control --reload-rules && udevadm trigger && echo "udev reloaded"

say "2. sysctl (DDS socket buffers)"
put /etc/sysctl.d/99-unicorn-dds.conf '# UNICORN car: CycloneDDS socket buffers 25 MiB (cyclonedds.xml asks for 26214400B)
net.core.rmem_max=26214400
net.core.wmem_max=26214400'
sysctl -p /etc/sysctl.d/99-unicorn-dds.conf

say "3. NetworkManager"
for f in /etc/NetworkManager/system-connections/*.nmconnection; do [ -f "$f" ] && cp -a "$f" "$B/"; done
if nmcli -t -f NAME con show | grep -qx lidar; then
  nmcli con modify lidar connection.autoconnect no && echo "lidar (old enp86s0 profile): autoconnect=no (kept)"
fi
if nmcli -t -f NAME con show | grep -qx soslab_gl5; then
  nmcli con modify soslab_gl5 connection.interface-name enp86s0 ipv4.method manual ipv4.addresses 10.110.1.3/24 ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 10
  echo "soslab_gl5 updated"
else
  nmcli con add type ethernet con-name soslab_gl5 ifname enp86s0 ipv4.method manual ipv4.addresses 10.110.1.3/24 ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 10
fi
if nmcli -t -f NAME con show | grep -qx livox_usb_eth; then
  nmcli con modify livox_usb_eth connection.interface-name enxc84d44290079 ipv4.method manual ipv4.addresses "192.168.0.2/24,192.168.1.5/24" connection.autoconnect yes
  echo "livox_usb_eth updated"
else
  nmcli con add type ethernet con-name livox_usb_eth ifname enxc84d44290079 ipv4.method manual ipv4.addresses "192.168.0.2/24,192.168.1.5/24" connection.autoconnect yes
fi
nmcli con up soslab_gl5 >/dev/null 2>&1 && echo "soslab_gl5 up" || echo "soslab_gl5 not up yet (GL-5 cable not connected?) - comes up by itself when it is"

say "4. linger for $U"
loginctl enable-linger "$U" && loginctl show-user "$U" -p Linger

say "5. apt: htop iw"
DEBIAN_FRONTEND=noninteractive apt-get install -y -q htop iw >/dev/null && echo "installed htop iw"

say "done. backups in $B"
