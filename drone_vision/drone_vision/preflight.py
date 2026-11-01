#!/usr/bin/env python3

# Copyright 2026 Ajaya Dahal
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
preflight_check: verify the companion computer before every field session.

    ros2 run drone_vision preflight_check          # system checks (no root needed)
    ros2 run drone_vision preflight_check --live   # + the running stack and PX4 (10 s)

Exit status 1 if anything FAILs. The checks themselves live in checks.py.
"""

import argparse
import getpass
import math
import os
import re
import shutil
import subprocess
import sys
import time

from drone_vision.checks import (
    check_boot_service, check_disk, check_fc_port, check_gcs, check_oak, check_oak_reconnects,
    check_power, check_resources, check_ros_env, check_uart, check_wifi_power_save, FAIL, PASS,
    WARN)

MODEL = '~/.local/share/drone_vision/models/YOLOv6_Nano-R2_COCO_512x288.rvc2.tar.xz'
COLORS = {PASS: '\033[32m', WARN: '\033[33m', FAIL: '\033[31m'}


def _read(path):
    try:
        with open(path) as f:
            return f.read()
    except OSError:
        return None


def _run(*cmd):
    if not shutil.which(cmd[0]):
        return None
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return None


def _service_active(name):
    return (_run('systemctl', 'is-active', name) or '').strip() == 'active'


def _oak_devices():
    devices = []
    root = '/sys/bus/usb/devices'
    for entry in sorted(os.listdir(root)) if os.path.isdir(root) else []:
        base = os.path.join(root, entry)
        if (_read(os.path.join(base, 'idVendor')) or '').strip() == '03e7':
            product = (_read(os.path.join(base, 'idProduct')) or '').strip()
            speed = (_read(os.path.join(base, 'speed')) or '0').strip()
            devices.append((product, int(float(speed))))
    return devices


def _oak_devnums():
    """USB device numbers of the OAK-D; the kernel assigns a new one on every (re)connect."""
    root = '/sys/bus/usb/devices'
    numbers = set()
    for entry in os.listdir(root) if os.path.isdir(root) else []:
        base = os.path.join(root, entry)
        if (_read(os.path.join(base, 'idVendor')) or '').strip() == '03e7':
            numbers.add((_read(os.path.join(base, 'devnum')) or '').strip())
    return numbers


def _mem_available_mb():
    for line in (_read('/proc/meminfo') or '').splitlines():
        if line.startswith('MemAvailable:'):
            return int(line.split()[1]) / 1024.0
    return float('inf')


def _vscode_running():
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                if b'.vscode-server' in f.read():
                    return True
        except OSError:
            continue
    return False


def _boot_service_findings():
    def user_unit(verb):
        return (_run('systemctl', '--user', verb, 'drone-vision.service') or '').strip()
    linger = _run('loginctl', 'show-user', getpass.getuser(), '-p', 'Linger', '--value')
    return check_boot_service(user_unit('is-enabled'), user_unit('is-active'),
                              (linger or '').strip())


def system_findings():
    serial0 = os.path.realpath('/dev/serial0') if os.path.exists('/dev/serial0') else None
    findings = [('UART', f) for f in check_uart(
        os.path.basename(serial0) if serial0 else None, _read('/proc/cmdline') or '',
        {tty: _service_active(f'serial-getty@{tty}.service') for tty in ('ttyS0', 'ttyAMA0')},
        _service_active('hciuart.service'))]
    findings += [('POWER', f) for f in check_power(
        _run('vcgencmd', 'get_throttled'), _read('/sys/class/thermal/thermal_zone0/temp'))]
    findings += [('OAK-D', f) for f in check_oak(_oak_devices())]
    findings += [('ROS', f) for f in check_ros_env(dict(os.environ))]
    findings += [('WIFI', f) for f in check_wifi_power_save(
        os.path.exists('/sys/class/net/wlan0'), _run('iw', 'dev', 'wlan0', 'get', 'power_save'))]
    findings += [('DISK', f) for f in check_disk(shutil.disk_usage(os.path.expanduser('~')).free)]
    findings += [('LOAD', f) for f in check_resources(
        os.getloadavg()[0], os.cpu_count() or 1, _mem_available_mb(), _vscode_running())]
    findings += [('BOOT', f) for f in _boot_service_findings()]
    model = os.path.expanduser(MODEL)
    findings.append(('MODEL', (PASS, 'pinned detector archive present') if os.path.isfile(model)
                     else (WARN, f'pinned model missing ({model}); the zoo copy may change')))
    if shutil.which('mavlink-routerd'):
        findings.append(('LINK', (PASS, 'mavlink-router running') if _service_active(
            'mavlink-router.service') else (FAIL, 'mavlink-router installed but not running')))
        conf = _read('/etc/mavlink-router/main.conf') or ''
        match = re.search(r'^\s*Device\s*=\s*(\S+)', conf, re.MULTILINE)
        device = match.group(1) if match else None
        findings += [('LINK', f) for f in check_fc_port(
            device, bool(device) and os.path.exists(device))]
    else:
        findings.append(('LINK', (WARN, 'mavlink-router not installed (see docs/SETUP.md)')))
    return findings


def live_findings(timeout_s=10.0):
    import rclpy
    from drone_vision_interfaces.msg import DroneControlStatus, PersonTracking
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('preflight_check')
    seen = {'status': None, 'tracking': 0, 'gcs': None}
    node.create_subscription(DroneControlStatus, '/drone_control/status',
                             lambda m: seen.update(status=m), 10)
    node.create_subscription(PersonTracking, '/vision/person_tracking',
                             lambda m: seen.update(tracking=seen['tracking'] + 1), 10)
    node.create_subscription(String, '/vision/gcs_host', lambda m: seen.update(gcs=m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.time() + timeout_s
    oak_seen, reconnects = _oak_devnums(), 0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        now_seen = _oak_devnums()
        if now_seen != oak_seen:
            reconnects += len(now_seen - oak_seen)
            oak_seen = now_seen
    node.destroy_node()
    rclpy.shutdown()
    s = seen['status']
    if s is None:
        return [('STACK', (FAIL, 'no /drone_control/status - is drone_control running?'))]
    rate = seen['tracking'] / timeout_s
    findings = [('CAMERA', f) for f in check_oak_reconnects(reconnects, timeout_s)] + [
        ('STACK', (PASS, f'drone_control state {s.state}, PX4 mode {s.flight_mode}')),
        ('PX4', (PASS, 'autopilot link OK') if s.link_ok else (FAIL, 'no PX4 heartbeat')),
        ('PX4', (PASS, 'PX4 safety parameters OK') if s.px4_config_ok
         else (FAIL, 'PX4 safety parameters: ' + s.px4_config_issues)),
        ('CAMERA', (PASS, f'camera publishing {rate:.1f} Hz') if s.camera_ok and rate >= 8.0
         else (FAIL if not s.camera_ok else WARN, f'camera publishing {rate:.1f} Hz')),
    ]
    if s.px4_config_ok and s.px4_config_issues:
        findings.append(('PX4', (WARN, s.px4_config_issues)))
    findings += [('GCS', f) for f in check_gcs(seen['gcs'])]
    if s.health_warnings:
        findings.append(('POWER', (FAIL, 'during flight stack run: ' + s.health_warnings)))
    if not math.isnan(s.ground_clearance_m):
        findings.append(('RANGE', (PASS, f'rangefinder {s.ground_clearance_m:.2f} m')))
    else:
        findings.append(('RANGE', (WARN, 'no downward rangefinder: fly over flat ground only')))
    return findings


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--live', action='store_true',
                        help='also check the running drone_vision stack and PX4 for 10 s')
    args, _ = parser.parse_known_args()
    findings = system_findings() + (live_findings() if args.live else [])
    color = sys.stdout.isatty()
    for area, (level, text) in findings:
        tag = f'{COLORS[level]}{level}\033[0m' if color else level
        print(f'[{tag}] {area:7s} {text}')
    failed = sum(1 for _, (level, _) in findings if level == FAIL)
    print(f'\n{failed} FAIL, {sum(1 for _, (lv, _) in findings if lv == WARN)} WARN')
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
