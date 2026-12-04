#!/usr/bin/env bash
# OS settings for the car computer (nuc14), from unicorn-racing/roboracer-agent-kit (os-reliability,
# wifi-low-latency, ros2-dds-qos). Fixes the WARNs of checks/car-check.sh from 2026-12-04.
# Run on the car:  ssh -t unicorn-car sudo bash os_tune.sh
# Idempotent. Does not restart NetworkManager (no WiFi drop) and does not reboot.
# Left out on purpose: SSH password login (laptops still use it), hotspot fallback.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
say() { printf '\n== %s\n' "$*"; }

say "never sleep (mask suspend targets)"
systemctl mask sleep.target suspend.target hibernate.target hybrid-sleep.target

say "CPU: power profile performance"
powerprofilesctl set performance
powerprofilesctl get

say "USB autosuspend off (now and at every boot, per device via udev)"
echo -1 > /sys/module/usbcore/parameters/autosuspend
for f in /sys/bus/usb/devices/*/power/control; do echo on > "$f"; done
cat > /etc/udev/rules.d/50-usb-no-autosuspend.rules <<'EOF'
# UNICORN car: keep every USB device awake (VESC, IMU, ELRS adapters, USB-LAN)
ACTION=="add", SUBSYSTEM=="usb", TEST=="power/control", ATTR{power/control}="on"
EOF
echo 'options usbcore autosuspend=-1' > /etc/modprobe.d/usb-no-autosuspend.conf
udevadm control --reload

say "WiFi: drop the package file that sets powersave = 3 (ours, wifi-powersave-off.conf, stays)"
rm -f /etc/NetworkManager/conf.d/default-wifi-powersave-on.conf
grep -rn powersave /etc/NetworkManager/conf.d/ || true

say "WiFi regulatory domain KR (applies at the next boot / driver reload)"
echo 'options cfg80211 ieee80211_regdom=KR' > /etc/modprobe.d/cfg80211-regdom.conf
command -v iw >/dev/null && iw reg set KR || true

say "kernel: no automatic kernel updates (DKMS drivers break on a new kernel)"
apt-mark hold linux-image-generic linux-headers-generic linux-generic \
  "linux-image-$(uname -r)" "linux-headers-$(uname -r)" 2>/dev/null || true
apt-mark showhold

say "logs: cap docker and journald"
if [ ! -s /etc/docker/daemon.json ]; then
  mkdir -p /etc/docker
  printf '{\n  "log-driver": "json-file",\n  "log-opts": {"max-size": "20m", "max-file": "3"}\n}\n' > /etc/docker/daemon.json
  if [ -z "$(docker ps -q)" ]; then systemctl restart docker; else echo "containers running: docker restart skipped (applies at next boot)"; fi
else
  echo "/etc/docker/daemon.json exists, not touched:"; cat /etc/docker/daemon.json
fi
mkdir -p /etc/systemd/journald.conf.d
printf '[Journal]\nSystemMaxUse=500M\n' > /etc/systemd/journald.conf.d/size.conf
systemctl restart systemd-journald

say "DDS: IP fragment timeout 3 s"
printf '# UNICORN car (roboracer-agent-kit ros2-dds-qos)\nnet.ipv4.ipfrag_time=3\nnet.ipv4.ipfrag_high_thresh=134217728\n' \
  > /etc/sysctl.d/60-ros2-dds.conf
sysctl -p /etc/sysctl.d/60-ros2-dds.conf

say "done. Check with checks/car-check.sh (regdom: after the next reboot)"
