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

"""Unit tests for the pure safety/health checks."""

import struct

from drone_vision.checks import (
    check_boot_service, check_disk, check_gcs, check_oak, check_power, check_resources,
    check_ros_env, check_uart, check_wifi_power_save, decode_param_value, evaluate_px4_params,
    FAIL, parse_throttled, PASS, pi_health_warnings, WARN)
import pytest

SAFE = {'GF_ACTION': 2, 'GF_MAX_HOR_DIST': 35.0, 'GF_MAX_VER_DIST': 3.5,
        'RTL_RETURN_ALT': 3.0, 'COM_OF_LOSS_T': 1.0, 'COM_OBL_RC_ACT': 5, 'BAT_CRIT_THR': 0.07}


def evaluate(**overrides):
    params = dict(SAFE, **overrides)
    return evaluate_px4_params(params, battery_critical_percent=20.0, geofence_radius_m=30.0,
                               max_altitude_m=3.05)


def test_bytewise_int_param_decoding():
    raw = struct.unpack('<f', struct.pack('<i', 2))[0]
    assert raw != 2.0
    assert decode_param_value(raw, 6) == 2.0
    assert decode_param_value(3.5, 9) == 3.5


def test_safe_configuration_passes():
    assert evaluate() == ([], [])


@pytest.mark.parametrize('overrides, text', [
    ({'GF_ACTION': 0}, 'GF_ACTION=None'),
    ({'GF_ACTION': 1}, 'GF_ACTION=Warning'),
    ({'GF_MAX_HOR_DIST': 0.0}, 'horizontal geofence disabled'),
    ({'GF_MAX_VER_DIST': 0.0}, 'vertical geofence disabled'),
    ({'COM_OBL_RC_ACT': 6}, 'COM_OBL_RC_ACT=Terminate'),
    ({'COM_OBL_RC_ACT': 7}, 'COM_OBL_RC_ACT=Disarm'),
])
def test_unsafe_configurations_block(overrides, text):
    problems, _ = evaluate(**overrides)
    assert any(text in p for p in problems)


@pytest.mark.parametrize('overrides, text', [
    ({'RTL_RETURN_ALT': 60.0}, 'RTL_RETURN_ALT'),
    ({'BAT_CRIT_THR': 0.25}, 'BAT_CRIT_THR'),
    ({'COM_OF_LOSS_T': 5.0}, 'COM_OF_LOSS_T'),
    ({'GF_ACTION': 4}, 'Terminate'),
    ({'COM_OBL_RC_ACT': 2}, 'Stabilized'),
])
def test_risky_configurations_warn(overrides, text):
    problems, warnings = evaluate(**overrides)
    assert not problems and any(text in w for w in warnings)


def test_missing_params_block():
    problems, _ = evaluate_px4_params({}, 20.0, 30.0, 3.05)
    assert 'not read yet' in problems[0]


def test_throttled_decoding():
    assert parse_throttled('throttled=0x0') == []
    assert 'under-voltage NOW' in parse_throttled('throttled=0x50005')
    assert parse_throttled('garbage') is None


def test_pi_health_reports_only_current_problems():
    assert pi_health_warnings('throttled=0x50000', '45000') == []
    assert pi_health_warnings('throttled=0x1', '45000') == ['under-voltage NOW']
    assert pi_health_warnings('throttled=0x0', '83500') == ['CPU temperature 84 C']


# ----------------------------------------------------- preflight checks (real Pi outputs)
THIS_PI_CMDLINE = ('coherent_pool=1M 8250.nr_uarts=1 console=ttyS0,115200 console=tty1 '
                   'root=LABEL=writable rootfstype=ext4 rootwait fixrtc')


def levels(findings):
    return [level for level, _ in findings]


def test_uart_as_found_on_this_pi_fails_three_ways():
    findings = check_uart('ttyS0', THIS_PI_CMDLINE, {'ttyS0': True, 'ttyAMA0': False}, True)
    assert levels(findings).count(FAIL) == 3
    assert WARN in levels(findings)


def test_uart_correctly_configured_passes():
    findings = check_uart('ttyAMA0', 'console=tty1 root=LABEL=writable', {'ttyS0': False}, False)
    assert set(levels(findings)) == {PASS}


def test_power_checks():
    assert levels(check_power('throttled=0x0', '46738')) == [PASS]
    assert levels(check_power('throttled=0x50005', '46738'))[0] == FAIL
    assert levels(check_power('throttled=0x50000', '46738'))[0] == WARN
    assert levels(check_power(None, None)) == [WARN]


def test_oak_checks():
    assert levels(check_oak([])) == [FAIL]
    assert levels(check_oak([('2485', 480)])) == [PASS]
    assert levels(check_oak([('f63b', 480)])) == [WARN]
    assert levels(check_oak([('f63b', 5000)])) == [PASS]


def test_env_and_disk():
    assert levels(check_ros_env({'ROS_LOCALHOST_ONLY': '1'})) == [PASS]
    assert levels(check_ros_env({})) == [WARN]
    assert levels(check_disk(10 * 2 ** 30)) == [PASS]
    assert levels(check_disk(2 ** 28)) == [FAIL]


def test_wifi_power_save():
    assert check_wifi_power_save(False, None) == []
    assert levels(check_wifi_power_save(True, None)) == [WARN]  # iw missing (as on this Pi)
    assert levels(check_wifi_power_save(True, 'Power save: on\n')) == [WARN]
    assert levels(check_wifi_power_save(True, 'Power save: off\n')) == [PASS]


def test_gcs_heard():
    assert levels(check_gcs('192.168.4.23')) == [PASS]
    findings = check_gcs(None)
    assert levels(findings) == [WARN] and '14560' in findings[0][1]


def test_resources_as_measured_on_this_pi_with_vscode_attached():
    findings = check_resources(load1=18.2, cpus=4, mem_available_mb=512, vscode_running=True)
    assert levels(findings) == [WARN, WARN, WARN]
    assert 'VS Code' in findings[0][1]
    assert levels(check_resources(0.8, 4, 250, False)) == [FAIL]
    assert levels(check_resources(0.8, 4, 2400, False)) == [PASS]


def test_boot_service():
    assert levels(check_boot_service('enabled', 'active', 'yes')) == [PASS, PASS]
    assert levels(check_boot_service('enabled', 'inactive', 'no')) == [WARN]
    assert levels(check_boot_service('disabled', 'inactive', 'yes')) == [WARN]
    assert levels(check_boot_service('', '', '')) == [WARN]  # not installed
    assert FAIL in levels(check_boot_service('enabled', 'failed', 'yes'))
