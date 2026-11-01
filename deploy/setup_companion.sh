#!/usr/bin/env bash
# Configure a Raspberry Pi companion computer for drone_vision (idempotent, keeps backups).
#   sudo deploy/setup_companion.sh        everything: OS settings (serial port, Wi-Fi, OAK-D udev
#                                         rule, mavlink-router) plus the per-user parts
#   deploy/setup_companion.sh             without sudo: only the per-user parts (stack starts at
#                                         boot, shell settings, pinned model); lists the rest
#   deploy/setup_companion.sh --dry-run   show what would change
# Flight-controller link: a flight controller plugged into the Pi's USB is used if present,
# otherwise the GPIO UART (TELEM2); force one with --fc-device /dev/serial0 (or a USB path).
# Then reboot if told to, and run:  ros2 run drone_vision preflight_check
set -euo pipefail

DRY=0
FC_DEVICE=""
while (( $# )); do
  case "$1" in
    --dry-run) DRY=1 ;;
    --fc-device) FC_DEVICE="${2:?--fc-device needs a path}"; shift ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done
ROOT=0
(( EUID == 0 )) && ROOT=1
TARGET_USER="${SUDO_USER:-$(id -un)}"
if [[ "$TARGET_USER" == root ]]; then
  echo "Run this as the drone's user (with or without sudo), not as root." >&2
  exit 1
fi
TARGET_HOME="$(getent passwd "$TARGET_USER" | cut -d: -f6)"
TARGET_UID="$(id -u "$TARGET_USER")"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$(cd "$REPO/../.." && pwd)"
BOOT=/boot/firmware
[[ -d "$BOOT" ]] || BOOT=/boot
CMDLINE="$BOOT/cmdline.txt"
CONFIG="$BOOT/config.txt"
REBOOT=0
PENDING=()

note() { echo; echo "==> $*"; }
run() { if (( DRY )); then echo "    would run: $*"; else echo "    + $*"; "$@"; fi; }
# Root-only actions are skipped, and listed at the end, when not running under sudo.
root_run() {
  if (( ROOT || DRY )); then run "$@"; else echo "    needs sudo: $*"; PENDING+=("$*"); fi
}
# Per-user actions run as the drone's user even under sudo (correct file ownership).
as_user() {
  if (( ROOT )); then
    run runuser -u "$TARGET_USER" -- env HOME="$TARGET_HOME" \
      XDG_RUNTIME_DIR="/run/user/$TARGET_UID" "$@"
  else
    run "$@"
  fi
}

note "1. PX4 serial link on GPIO14/15 (wire to the flight controller's TELEM2)"
if grep -Eq 'console=(serial0|ttyS0|ttyAMA0),' "$CMDLINE"; then
  echo "  kernel console is on the UART: removing it"
  root_run cp -n "$CMDLINE" "$CMDLINE.drone_vision.bak"
  root_run sed -i -E 's/console=(serial0|ttyS0|ttyAMA0),[0-9]+ ?//g' "$CMDLINE"
  REBOOT=1
else
  echo "  OK: no kernel console on the UART"
fi
if ! grep -Eq '^dtoverlay=disable-bt' "$CONFIG"; then
  echo "  GPIO14/15 use the mini-UART (no parity/error detection, loses bytes at 921600 baud):"
  echo "  moving the PL011 UART there (Bluetooth off)"
  root_run cp -n "$CONFIG" "$CONFIG.drone_vision.bak"
  root_run sh -c "printf '\n[all]\nenable_uart=1\ndtoverlay=disable-bt\n' >> '$CONFIG'"
  REBOOT=1
else
  echo "  OK: dtoverlay=disable-bt present"
fi
for unit in serial-getty@ttyS0.service serial-getty@ttyAMA0.service hciuart.service; do
  if systemctl is-enabled "$unit" >/dev/null 2>&1 || systemctl is-active "$unit" >/dev/null 2>&1; then
    echo "  $unit would talk on the PX4 UART: disabling"
    root_run systemctl disable --now "$unit"
    root_run systemctl mask "$unit"
  fi
done
if ! id -nG "$TARGET_USER" | grep -qw dialout; then
  root_run usermod -aG dialout "$TARGET_USER"
fi

note "2. Wi-Fi power saving off (avoids video/MAVLink latency spikes)"
HOOK=/etc/networkd-dispatcher/routable.d/50-drone-vision-wifi-powersave
if systemctl is-active --quiet NetworkManager; then
  NM_CONF=/etc/NetworkManager/conf.d/99-drone-vision-wifi.conf
  if grep -qs 'wifi.powersave = 2' "$NM_CONF"; then
    echo "  OK: $NM_CONF"
  else
    root_run sh -c "printf '[connection]\nwifi.powersave = 2\n' > $NM_CONF"
  fi
elif [[ -d /etc/networkd-dispatcher/routable.d ]]; then
  # Ubuntu Server (netplan + systemd-networkd + wpa_supplicant), e.g. this Pi image
  if ! command -v iw >/dev/null; then
    root_run env DEBIAN_FRONTEND=noninteractive apt-get install -y iw ||
      echo "  could not install 'iw' (offline?) - re-run later"
  fi
  if cmp -s "$REPO/deploy/wifi-powersave-off" "$HOOK"; then
    echo "  OK: $HOOK"
  else
    root_run install -m 755 "$REPO/deploy/wifi-powersave-off" "$HOOK"
  fi
  if [[ -e /sys/class/net/wlan0 ]] && ! iw dev wlan0 get power_save 2>/dev/null | grep -q ': off'; then
    root_run iw dev wlan0 set power_save off || echo "  could not set it now (applies on next connect)"
  fi
else
  echo "  unknown network stack: run 'iw dev wlan0 set power_save off' at every boot"
fi

note "3. mavlink-router: one serial link shared by PX4, QGC, drone_control and mavlink_listener"
MR_SRC="$TARGET_HOME/mavlink-router"
if command -v mavlink-routerd >/dev/null; then
  echo "  OK: $(command -v mavlink-routerd) installed"
else
  if [[ ! -x "$MR_SRC/build/src/mavlink-routerd" ]]; then
    echo "  building mavlink-router as $TARGET_USER (internet needed, ~5 min on a Pi 4)"
    as_user "$REPO/deploy/build_mavlink_router.sh" "$MR_SRC"
  fi
  root_run install -m 755 "$MR_SRC/build/src/mavlink-routerd" /usr/bin/mavlink-routerd
  root_run install -m 644 "$MR_SRC/build/mavlink-router.service" \
    /lib/systemd/system/mavlink-router.service
fi
MR_CHANGED=0
MR_CONF=/etc/mavlink-router/main.conf
if [[ -z "$FC_DEVICE" ]]; then
  FC_DEVICE="$(find /dev/serial/by-id \( -iname 'usb-*px4*-if00' -o -iname 'usb-*ardupilot*-if00' \
                 -o -iname 'usb-*pixhawk*-if00' -o -iname 'usb-*cubepilot*-if00' \) 2>/dev/null |
               sort | head -1 || true)"
  if [[ -n "$FC_DEVICE" ]]; then
    echo "  flight controller found on USB: $FC_DEVICE"
    echo "  (PX4 refuses to arm with USB connected unless CBRK_USB_CHK=197848; see docs/SETUP.md)"
  else
    FC_DEVICE=/dev/serial0
    echo "  no flight controller on USB: using the GPIO UART $FC_DEVICE (TELEM2)"
  fi
fi
MR_NEW="$(mktemp)"
trap 'rm -f "$MR_NEW"' EXIT
sed -e "s#^Device = .*#Device = $FC_DEVICE#" "$REPO/drone_vision/config/mavlink-router.conf" > "$MR_NEW"
if ! cmp -s "$MR_CONF" "$MR_NEW"; then
  if [[ -f "$MR_CONF" ]]; then root_run cp "$MR_CONF" "$MR_CONF.drone_vision.bak"; fi
  root_run install -D -m 644 "$MR_NEW" "$MR_CONF"
  MR_CHANGED=1
fi
MR_DROPIN=/etc/systemd/system/mavlink-router.service.d/10-drone-vision.conf
if ! cmp -s "$MR_DROPIN" "$REPO/deploy/mavlink-router-override.conf"; then
  root_run install -D -m 644 "$REPO/deploy/mavlink-router-override.conf" "$MR_DROPIN"
  MR_CHANGED=1
fi
if (( MR_CHANGED )); then
  root_run systemctl daemon-reload
  root_run systemctl enable mavlink-router.service
  root_run systemctl restart mavlink-router.service
elif ! systemctl is-active --quiet mavlink-router.service; then
  root_run systemctl enable --now mavlink-router.service
else
  echo "  OK: mavlink-router running with this configuration"
fi

note "4. Start the drone_vision stack at boot (systemd user service + lingering)"
LEGACY=/etc/systemd/system/drone-vision.service
if [[ -f "$LEGACY" ]]; then
  echo "  removing the old system-wide unit (it would start the stack twice)"
  root_run systemctl disable --now drone-vision.service
  root_run rm -f "$LEGACY"
fi
if [[ "$(loginctl show-user "$TARGET_USER" -p Linger --value 2>/dev/null)" == yes ]]; then
  echo "  OK: lingering enabled (user services start at boot, without a login)"
else
  run loginctl enable-linger "$TARGET_USER" || {
    echo "    needs sudo: loginctl enable-linger $TARGET_USER"
    PENDING+=("loginctl enable-linger $TARGET_USER")
  }
fi
if (( ROOT && ! DRY )); then  # the user's systemd instance appears once lingering is on
  for _ in $(seq 10); do [[ -S "/run/user/$TARGET_UID/bus" ]] && break; sleep 1; done
fi
UNIT="$TARGET_HOME/.config/systemd/user/drone-vision.service"
NEW_UNIT="$(sed -e "s#@WS@#$WS#g" "$REPO/deploy/drone-vision.service.in")"
UNIT_CHANGED=0
if [[ "$(cat "$UNIT" 2>/dev/null)" != "$NEW_UNIT" ]]; then
  as_user mkdir -p "$(dirname "$UNIT")"
  if (( DRY )); then
    echo "    would write $UNIT (workspace $WS)"
  else
    printf '%s\n' "$NEW_UNIT" | as_user tee "$UNIT" >/dev/null
    echo "    + wrote $UNIT"
  fi
  UNIT_CHANGED=1
fi
as_user systemctl --user daemon-reload
as_user systemctl --user enable drone-vision.service
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo "  workspace not built yet: colcon build, then: systemctl --user start drone-vision"
elif (( UNIT_CHANGED )); then
  as_user systemctl --user restart drone-vision.service
else
  as_user systemctl --user start drone-vision.service
fi

note "5. OAK-D USB access (Luxonis udev rule)"
UDEV_RULE=/etc/udev/rules.d/80-movidius.rules
if grep -qs '03e7' "$UDEV_RULE"; then
  echo "  OK: $UDEV_RULE"
else
  root_run sh -c "echo 'SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"03e7\", MODE=\"0666\"' > $UDEV_RULE"
  root_run udevadm control --reload-rules
  root_run udevadm trigger
  echo "  re-plug the OAK-D"
fi

note "6. Pin the detector model (no zoo downloads or silent model changes in the field)"
MODEL="$TARGET_HOME/.local/share/drone_vision/models/YOLOv6_Nano-R2_COCO_512x288.rvc2.tar.xz"
if [[ -f "$MODEL" ]]; then
  echo "  OK: $MODEL"
else
  SRC="$(find "$WS/.depthai_cached_models" "$TARGET_HOME/.depthai_cached_models" \
           -name 'YOLOv6_Nano-R2_COCO_*.rvc2.tar.xz' 2>/dev/null | head -1 || true)"
  if [[ -n "$SRC" ]]; then
    as_user install -D -m 644 "$SRC" "$MODEL"
  else
    echo "  no cached model found: run camera_node once with internet, then re-run this script"
  fi
fi

note "7. Interactive shells use the same ROS settings as the service"
BASHRC="$TARGET_HOME/.bashrc"
if grep -q 'ROS_LOCALHOST_ONLY=1' "$BASHRC" 2>/dev/null; then
  echo "  OK: $BASHRC"
else
  as_user sh -c "printf '\n# drone_vision (same as the drone-vision service)\nexport ROS_LOCALHOST_ONLY=1\nexport ROS_DOMAIN_ID=42\n' >> '$BASHRC'"
fi

echo
if (( ${#PENDING[@]} )); then
  echo "NOT DONE: ${#PENDING[@]} step(s) above need root. Run:  sudo $REPO/deploy/setup_companion.sh"
fi
if (( REBOOT && ROOT && ! DRY )); then
  echo "REBOOT REQUIRED for the serial-port changes, then run: ros2 run drone_vision preflight_check"
else
  echo "Then run: ros2 run drone_vision preflight_check"
fi
