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
Pure safety/health checks shared by drone_control and the preflight tool (unit-testable).

Every function takes plain values (parameter dicts, file contents, command output) and
returns findings; nothing here touches the network, ROS or the filesystem.
"""

import re
import struct
from typing import Dict, List, Optional, Tuple

PX4_SAFETY_PARAMS = ('GF_ACTION', 'GF_MAX_HOR_DIST', 'GF_MAX_VER_DIST', 'RTL_RETURN_ALT',
                     'COM_OF_LOSS_T', 'COM_OBL_RC_ACT', 'BAT_CRIT_THR')
# Checked when the autopilot has them; never required, so a renamed or removed parameter in
# another PX4 version cannot block follow mode forever. COM_OBL_ACT exists up to PX4 1.13.
PX4_OPTIONAL_PARAMS = ('COM_LOW_BAT_ACT', 'COM_OBL_ACT')
GF_ACTIONS = {0: 'None', 1: 'Warning', 2: 'Hold', 3: 'Return', 4: 'Terminate', 5: 'Land'}
# PX4 1.13 / 1.14 labels where they differ; -1 (Disabled) exists up to 1.13.
OFFBOARD_LOSS_ACTIONS = {-1: 'Disabled', 0: 'Position', 1: 'Altitude', 2: 'Manual/Stabilized',
                         3: 'Return', 4: 'Land', 5: 'Hold', 6: 'Terminate', 7: 'Lockdown/Disarm'}
OFFBOARD_LOSS_NO_RC_ACTIONS = {-1: 'Disabled', 0: 'Land', 1: 'Hold', 2: 'Return', 3: 'Terminate',
                               4: 'Lockdown'}
LOW_BATTERY_ACTIONS = {0: 'Warning', 2: 'Land', 3: 'Return, then Land'}
MAV_PARAM_TYPE_REAL32 = 9
MAV_PARAM_TYPE_REAL64 = 10


def decode_param_value(value: float, param_type: int) -> float:
    """
    Decode PARAM_VALUE.param_value.

    PX4 uses the MAVLink "bytewise" encoding: integer parameters travel as the raw int32 bit
    pattern inside the float field, so reading them as floats gives garbage (e.g. 2 -> 2.8e-45).
    """
    if param_type in (MAV_PARAM_TYPE_REAL32, MAV_PARAM_TYPE_REAL64):
        return float(value)
    return float(struct.unpack('<i', struct.pack('<f', value))[0])


def evaluate_px4_params(params: Dict[str, float], battery_critical_percent: float,
                        geofence_radius_m: float, max_altitude_m: float
                        ) -> Tuple[List[str], List[str]]:
    """Return (problems that must block follow mode, warnings) for PX4's own safety setup."""
    missing = [name for name in PX4_SAFETY_PARAMS if name not in params]
    if missing:
        return [f"PX4 params not read yet: {', '.join(missing)}"], []
    problems, warnings = [], []
    action = int(params['GF_ACTION'])
    action_name = GF_ACTIONS.get(action, str(action))
    if action in (0, 1):
        problems.append(f'PX4 GF_ACTION={action_name}: geofence does nothing (set Hold or Land)')
    elif action == 4:
        warnings.append('GF_ACTION=Terminate stops the motors near people')
    horizontal = params['GF_MAX_HOR_DIST']
    vertical = params['GF_MAX_VER_DIST']
    if horizontal <= 0.0:
        problems.append('PX4 horizontal geofence disabled (GF_MAX_HOR_DIST=0)')
    elif horizontal < geofence_radius_m:
        warnings.append('GF_MAX_HOR_DIST is inside the node geofence; PX4 triggers first')
    if vertical <= 0.0:
        problems.append('PX4 vertical geofence disabled (GF_MAX_VER_DIST=0)')
    elif vertical < max_altitude_m:
        warnings.append('GF_MAX_VER_DIST is below the node ceiling; PX4 triggers first')
    if vertical > 0.0 and params['RTL_RETURN_ALT'] > vertical:
        warnings.append('RTL_RETURN_ALT > GF_MAX_VER_DIST: an RTL would climb through the fence')
    if params['COM_OF_LOSS_T'] > 2.0:
        warnings.append(
            f"COM_OF_LOSS_T={params['COM_OF_LOSS_T']:.1f}s: slow offboard-loss reaction")
    # Offboard loss = any Pi brown-out or node crash, i.e. far more likely than a fence breach.
    loss_action = int(params['COM_OBL_RC_ACT'])
    loss_name = OFFBOARD_LOSS_ACTIONS.get(loss_action, str(loss_action))
    if loss_action in (6, 7):
        problems.append(f'PX4 COM_OBL_RC_ACT={loss_name}: a companion crash would drop the '
                        'vehicle (set Hold or Position)')
    elif loss_action == -1:
        problems.append('PX4 COM_OBL_RC_ACT=Disabled: after a companion crash the vehicle '
                        'keeps flying its last setpoint (set Hold or Position)')
    elif loss_action == 2:
        warnings.append(f'COM_OBL_RC_ACT={loss_name}: offboard loss leaves the pilot without '
                        'position hold')
    if 'COM_OBL_ACT' in params:  # PX4 <= 1.13: offboard loss while RC is also unavailable
        no_rc_action = int(params['COM_OBL_ACT'])
        if no_rc_action in (-1, 3, 4):
            name = OFFBOARD_LOSS_NO_RC_ACTIONS.get(no_rc_action, str(no_rc_action))
            problems.append(f'PX4 COM_OBL_ACT={name}: offboard loss without RC would not land '
                            'the vehicle safely (set Land or Hold)')
    if 'COM_LOW_BAT_ACT' in params and int(params['COM_LOW_BAT_ACT']) == 0:
        warnings.append('COM_LOW_BAT_ACT=Warning: PX4 never lands on an empty battery '
                        '(set 3: Return at critical, land at emergency)')
    if params['BAT_CRIT_THR'] * 100.0 >= battery_critical_percent:
        warnings.append('battery_critical_percent must stay above PX4 BAT_CRIT_THR')
    return problems, warnings


THROTTLE_BITS = {
    0: 'under-voltage NOW', 1: 'CPU frequency capped NOW', 2: 'throttled NOW',
    3: 'soft temperature limit NOW', 16: 'under-voltage occurred since boot',
    18: 'throttling occurred since boot',
}


def parse_throttled(output: str) -> Optional[List[str]]:
    """Decode `vcgencmd get_throttled` (e.g. 'throttled=0x50005'); None if unparsable."""
    match = re.search(r'throttled=(0x[0-9a-fA-F]+)', output or '')
    if not match:
        return None
    value = int(match.group(1), 16)
    return [text for bit, text in THROTTLE_BITS.items() if value & (1 << bit)]


def pi_health_warnings(throttled_output: Optional[str], cpu_temp_millic: Optional[str],
                       temp_limit_c: float = 80.0) -> List[str]:
    """List current Raspberry Pi power/thermal problems worth telling the pilot about."""
    warnings = []
    flags = parse_throttled(throttled_output) if throttled_output else None
    if flags:
        warnings.extend(f for f in flags if f.endswith('NOW'))
    if cpu_temp_millic:
        try:
            temp_c = int(cpu_temp_millic.strip()) / 1000.0
        except ValueError:
            temp_c = None
        if temp_c is not None and temp_c >= temp_limit_c:
            warnings.append(f'CPU temperature {temp_c:.0f} C')
    return warnings


# ------------------------------------------------------------- companion-computer preflight
PASS, WARN, FAIL = 'PASS', 'WARN', 'FAIL'
Finding = Tuple[str, str]


def check_uart(serial0_target: Optional[str], cmdline: str, getty_active: Dict[str, bool],
               bluetooth_uart_active: bool) -> List[Finding]:
    """Check that the PX4 TELEM2 UART is the PL011 with no Linux console or login on it."""
    findings = []
    if serial0_target is None:
        findings.append((FAIL, 'no /dev/serial0: enable_uart=1 missing in config.txt'))
    elif serial0_target.endswith('ttyS0'):
        findings.append((FAIL, 'serial0 is the mini-UART (ttyS0): small FIFO, no parity or '
                               'error detection, drops bytes at 921600 baud - add '
                               'dtoverlay=disable-bt'))
    else:
        findings.append((PASS, f'serial0 -> {serial0_target} (PL011)'))
    consoles = [arg for arg in cmdline.split()
                if re.match(r'console=(serial0|serial1|ttyS0|ttyAMA0)\b', arg)]
    if consoles:
        findings.append((FAIL, 'Linux console on the PX4 UART (' + ' '.join(consoles) +
                               ') - remove it from cmdline.txt'))
    else:
        findings.append((PASS, 'no kernel console on the serial port'))
    busy = [tty for tty, active in getty_active.items() if active]
    if busy:
        findings.append((FAIL, 'login prompt (getty) running on ' + ', '.join(busy)))
    else:
        findings.append((PASS, 'no login prompt on the serial ports'))
    if bluetooth_uart_active:
        findings.append((WARN, 'hciuart (Bluetooth) is running - disable it with disable-bt'))
    return findings


def check_power(throttled_output: Optional[str], cpu_temp_millic: Optional[str]) -> List[Finding]:
    flags = parse_throttled(throttled_output) if throttled_output else None
    if flags is None:
        return [(WARN, 'vcgencmd not available - cannot check Pi power/thermal state')]
    findings = []
    now = [f for f in flags if f.endswith('NOW')]
    if any('under-voltage' in f for f in now):
        findings.append((FAIL, 'Pi is UNDER-VOLTAGE right now - fix the 5 V supply'))
    elif now:
        findings.append((WARN, 'Pi throttling now: ' + ', '.join(now)))
    elif flags:
        findings.append((WARN, 'since boot: ' + ', '.join(flags) + ' - check supply/cooling'))
    else:
        findings.append((PASS, 'Pi power and clocks OK'))
    findings.extend((WARN, w) for w in pi_health_warnings(None, cpu_temp_millic, 75.0))
    return findings


def check_oak(devices: List[Tuple[str, int]]) -> List[Finding]:
    """devices: (usb product id, link speed Mbps) for every Luxonis (03e7) USB device."""
    if not devices:
        return [(FAIL, 'OAK-D not connected (no 03e7 USB device)')]
    findings = []
    for product, speed in devices:
        if product == '2485':
            findings.append((PASS, 'OAK-D connected (bootloader mode; link speed is checked '
                                   'while camera_node runs)'))
        elif speed < 5000:
            findings.append((WARN, f'OAK-D running at USB {speed} Mbps - use a blue USB3 port '
                                   'and a USB3 cable (tracking rate halves on USB2)'))
        else:
            findings.append((PASS, f'OAK-D running at {speed} Mbps (USB3)'))
    return findings


def check_oak_reconnects(reconnects: int, seconds: float) -> List[Finding]:
    """USB re-enumerations of the OAK-D while camera_node runs; a loop means a power brown-out."""
    if reconnects >= 2:
        return [(FAIL, f'OAK-D re-connected {reconnects} times in {seconds:.0f} s: it browns out '
                       'when its cameras start - connect its external 5 V supply (the Pi USB '
                       'port cannot power it, especially with the flight controller on USB too)')]
    if reconnects == 1:
        return [(WARN, 'OAK-D re-connected once during the check (camera_node restarting?)')]
    return []


def check_ros_env(env: Dict[str, str]) -> List[Finding]:
    if env.get('ROS_LOCALHOST_ONLY') == '1':
        return [(PASS, 'ROS_LOCALHOST_ONLY=1 (no ROS traffic on the field Wi-Fi)')]
    return [(WARN, 'ROS_LOCALHOST_ONLY is not 1: any ROS 2 machine on the Wi-Fi can publish '
                   '/vision/person_tracking or call /vision/enable_tracking')]


def check_wifi_power_save(has_wlan: bool, iw_output: Optional[str]) -> List[Finding]:
    """`iw dev wlan0 get power_save` output (readable without root); None if iw is missing."""
    if not has_wlan:
        return []
    if iw_output is None or 'Power save' not in iw_output:
        return [(WARN, 'cannot read Wi-Fi power saving (iw missing: run setup_companion.sh)')]
    if 'Power save: off' in iw_output:
        return [(PASS, 'Wi-Fi power saving off')]
    return [(WARN, 'Wi-Fi power saving is ON: expect video/MAVLink stalls '
                   '(run deploy/setup_companion.sh)')]


def check_gcs(gcs_host: Optional[str]) -> List[Finding]:
    """Whether mavlink_listener has heard QGC directly (video and selections depend on it)."""
    if gcs_host:
        return [(PASS, f'ground station heard at {gcs_host}: video is sent there')]
    return [(WARN, 'QGC not heard on UDP 14560: video goes to gcs_host_fallback - add '
                   '<pi-ip>:14560 as a target host of the QGC UDP link (docs/SETUP.md)')]


def check_fc_port(device: Optional[str], exists: bool) -> List[Finding]:
    """Report the flight-controller port configured in mavlink-router."""
    if not device:
        return [(WARN, 'mavlink-router has no flight-controller port configured')]
    if not exists:
        return [(FAIL, f'flight-controller port {device} missing: flight controller unplugged '
                       'or not powered')]
    kind = 'USB' if '/by-id/' in device or 'ttyACM' in device else 'UART'
    return [(PASS, f'flight controller on {kind}: {device}')]


def check_resources(load1: float, cpus: int, mem_available_mb: float,
                    vscode_running: bool) -> List[Finding]:
    """Companion headroom; VS Code Remote + Pylance alone took ~1.5 GB and load 18 on this Pi."""
    findings = []
    if vscode_running:
        findings.append((WARN, 'VS Code Remote server is running here (GBs of RAM, CPU for '
                               'Pylance): disconnect VS Code from the drone before flying'))
    if mem_available_mb < 300.0:
        findings.append((FAIL, f'only {mem_available_mb:.0f} MB RAM available: the vision and '
                               'control nodes will be starved'))
    elif mem_available_mb < 700.0:
        findings.append((WARN, f'only {mem_available_mb:.0f} MB RAM available'))
    if load1 > cpus:
        findings.append((WARN, f'CPU overloaded: load {load1:.1f} on {cpus} cores'))
    if not findings:
        findings.append((PASS, f'load {load1:.1f} on {cpus} cores, '
                               f'{mem_available_mb:.0f} MB RAM available'))
    return findings


def check_boot_service(enabled: str, active: str, linger: str) -> List[Finding]:
    """`systemctl --user is-enabled/is-active drone-vision` and the user's Linger setting."""
    findings = []
    if enabled != 'enabled':
        findings.append((WARN, 'the stack does not start at boot: run '
                               'deploy/setup_companion.sh'))
    elif linger != 'yes':
        findings.append((WARN, 'drone-vision starts only after a login: '
                               'loginctl enable-linger (deploy/setup_companion.sh)'))
    else:
        findings.append((PASS, 'stack starts at boot (drone-vision user service)'))
    if active == 'failed':
        findings.append((FAIL, 'drone-vision service failed: journalctl --user -u drone-vision'))
    elif active == 'active':
        findings.append((PASS, 'drone-vision service running'))
    return findings


def check_disk(free_bytes: int) -> List[Finding]:
    gib = free_bytes / 2 ** 30
    if gib < 0.5:
        return [(FAIL, f'only {gib:.1f} GiB free - logs/bags will fail')]
    if gib < 2.0:
        return [(WARN, f'only {gib:.1f} GiB free')]
    return [(PASS, f'{gib:.1f} GiB free')]
