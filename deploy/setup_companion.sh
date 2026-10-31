#!/usr/bin/env bash
# Configure a Raspberry Pi companion computer for drone_vision (idempotent, keeps backups).
#   sudo deploy/setup_companion.sh            apply
#   deploy/setup_companion.sh --dry-run       show what would change (no root needed)
# Then reboot if told to, and run:  ros2 run drone_vision preflight_check
set -euo pipefail

DRY=0
[[ "${1:-}" == "--dry-run" ]] && DRY=1
if (( ! DRY )) && (( EUID != 0 )); then
  echo "Run with sudo, or with --dry-run to preview." >&2
  exit 1
fi

run() { if (( DRY )); then echo "    would run: $*"; else echo "    + $*"; "$@"; fi; }
note() { echo; echo "==> $*"; }

TARGET_USER="${SUDO_USER:-$(id -un)}"
TARGET_HOME="$(getent passwd "$TARGET_USER" | cut -d: -f6)"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$(cd "$REPO/../.." && pwd)"
BOOT=/boot/firmware
[[ -d "$BOOT" ]] || BOOT=/boot
CMDLINE="$BOOT/cmdline.txt"
CONFIG="$BOOT/config.txt"
REBOOT=0

note "1. PX4 serial link on GPIO14/15 (wire to the flight controller's TELEM2)"
if grep -Eq 'console=(serial0|ttyS0|ttyAMA0),' "$CMDLINE"; then
  echo "  kernel console is on the UART: removing it"
  run cp -n "$CMDLINE" "$CMDLINE.drone_vision.bak"
  run sed -i -E 's/console=(serial0|ttyS0|ttyAMA0),[0-9]+ ?//g' "$CMDLINE"
  REBOOT=1
else
  echo "  OK: no kernel console on the UART"
fi
if ! grep -Eq '^dtoverlay=disable-bt' "$CONFIG"; then
  echo "  GPIO14/15 use the mini-UART (baud drifts with the core clock): moving the PL011 there"
  run cp -n "$CONFIG" "$CONFIG.drone_vision.bak"
  run sh -c "printf '\n[all]\nenable_uart=1\ndtoverlay=disable-bt\n' >> '$CONFIG'"
  REBOOT=1
else
  echo "  OK: dtoverlay=disable-bt present"
fi
for unit in serial-getty@ttyS0.service serial-getty@ttyAMA0.service hciuart.service; do
  if systemctl is-enabled "$unit" >/dev/null 2>&1 || systemctl is-active "$unit" >/dev/null 2>&1; then
    echo "  $unit would talk on the PX4 UART: disabling"
    run systemctl disable --now "$unit"
    run systemctl mask "$unit"
  fi
done
if ! id -nG "$TARGET_USER" | grep -qw dialout; then
  run usermod -aG dialout "$TARGET_USER"
fi

note "2. Wi-Fi power saving off (avoids video/MAVLink latency spikes)"
if systemctl is-active --quiet NetworkManager; then
  run sh -c "printf '[connection]\nwifi.powersave = 2\n' > /etc/NetworkManager/conf.d/99-drone-vision-wifi.conf"
elif [[ -d /etc/networkd-dispatcher/routable.d ]]; then
  # Ubuntu Server (netplan + systemd-networkd + wpa_supplicant), e.g. this Pi image
  if ! command -v iw >/dev/null; then
    run apt-get install -y iw || echo "  could not install 'iw' (offline?) - re-run later"
  fi
  run install -m 755 "$REPO/deploy/wifi-powersave-off" \
    /etc/networkd-dispatcher/routable.d/50-drone-vision-wifi-powersave
  if [[ -e /sys/class/net/wlan0 ]] && command -v iw >/dev/null; then
    run iw dev wlan0 set power_save off || echo "  could not set power_save now (applies on next connect)"
  fi
else
  echo "  unknown network stack: run 'iw dev wlan0 set power_save off' at every boot"
fi

note "3. mavlink-router (one serial link shared by PX4 <-> QGC, drone_control, mavlink_listener)"
if command -v mavlink-routerd >/dev/null; then
  if [[ -f /etc/mavlink-router/main.conf ]] && ! cmp -s /etc/mavlink-router/main.conf "$REPO/drone_vision/config/mavlink-router.conf"; then
    run cp /etc/mavlink-router/main.conf /etc/mavlink-router/main.conf.drone_vision.bak
  fi
  run install -D -m 644 "$REPO/drone_vision/config/mavlink-router.conf" /etc/mavlink-router/main.conf
  run systemctl enable --now mavlink-router.service
else
  echo "  NOT INSTALLED: build it from https://github.com/mavlink-router/mavlink-router"
  echo "  (meson + ninja), then re-run this script"
fi

note "4. Start drone_vision on boot (systemd)"
SERVICE=/etc/systemd/system/drone-vision.service
if (( DRY )); then
  echo "    would write $SERVICE for user $TARGET_USER, workspace $WS"
else
  sed -e "s#@USER@#$TARGET_USER#g" -e "s#@HOME@#$TARGET_HOME#g" -e "s#@WS@#$WS#g" \
    "$REPO/deploy/drone-vision.service.in" > "$SERVICE"
  echo "    + wrote $SERVICE"
fi
run systemctl daemon-reload
run systemctl enable drone-vision.service

note "5. OAK-D USB access for the service user (Luxonis udev rule)"
UDEV_RULE=/etc/udev/rules.d/80-movidius.rules
if grep -qs '03e7' "$UDEV_RULE"; then
  echo "  OK: $UDEV_RULE"
else
  run sh -c "echo 'SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"03e7\", MODE=\"0666\"' > $UDEV_RULE"
  run udevadm control --reload-rules
  run udevadm trigger
  echo "  re-plug the OAK-D"
fi

note "6. Pin the detector model (no zoo downloads or silent model changes in the field)"
MODEL_DIR="$TARGET_HOME/.local/share/drone_vision/models"
MODEL="$MODEL_DIR/YOLOv6_Nano-R2_COCO_512x288.rvc2.tar.xz"
if [[ -f "$MODEL" ]]; then
  echo "  OK: $MODEL"
else
  SRC="$(ls "$WS"/.depthai_cached_models/*/YOLOv6_Nano-R2_COCO_*.rvc2.tar.xz \
            "$TARGET_HOME"/.depthai_cached_models/*/YOLOv6_Nano-R2_COCO_*.rvc2.tar.xz 2>/dev/null | head -1 || true)"
  if [[ -n "$SRC" ]]; then
    run sudo -u "$TARGET_USER" install -D -m 644 "$SRC" "$MODEL"
  else
    echo "  no cached model found: run camera_node once with internet, then re-run this script"
  fi
fi

note "7. Interactive shells use the same ROS settings as the service"
BASHRC="$TARGET_HOME/.bashrc"
if ! grep -q 'ROS_LOCALHOST_ONLY=1' "$BASHRC" 2>/dev/null; then
  run sudo -u "$TARGET_USER" sh -c "printf '\n# drone_vision\nexport ROS_LOCALHOST_ONLY=1\nexport ROS_DOMAIN_ID=42\n' >> '$BASHRC'"
fi

echo
if (( REBOOT )); then
  echo "REBOOT REQUIRED for the serial changes, then run: ros2 run drone_vision preflight_check"
else
  echo "Done. Run: ros2 run drone_vision preflight_check"
fi
