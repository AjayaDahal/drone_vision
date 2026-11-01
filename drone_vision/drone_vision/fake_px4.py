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
fake_px4: a kinematic PX4 stand-in speaking real MAVLink 2 over UDP, for bench tests.

NOT a flight simulator. It reproduces the PX4 behaviours drone_control depends on:
* HEARTBEAT with PX4 custom_mode encoding, LOCAL_POSITION_NED, ATTITUDE, HOME_POSITION,
  SYS_STATUS, GPS_RAW_INT, EXTENDED_SYS_STATE, COMMAND_ACK;
* MAV_CMD_DO_SET_MODE decoded like PX4 Commander ((uint8_t)param2 main, param3 sub);
* OFFBOARD only accepted while setpoints stream, and the offboard-loss failsafe
  (falls back to POSCTL after `offboard_loss_timeout_s` without setpoints);
* SET_POSITION_TARGET_LOCAL_NED in MAV_FRAME_BODY_NED (velocity, yaw rate) and
  MAV_FRAME_LOCAL_NED (position, yaw).

Run on the bench:  ros2 run drone_vision fake_px4 --auto-offboard 5
"""

import argparse
import math
import struct
import time

from drone_vision.px4_link import mavlink, PX4_MODES, px4_mode_name
from pymavlink import mavutil

POSCTL = PX4_MODES['POSCTL']
OFFBOARD = PX4_MODES['OFFBOARD']
INT32 = mavlink.MAV_PARAM_TYPE_INT32
REAL32 = mavlink.MAV_PARAM_TYPE_REAL32
SAFE_PARAMS = {
    'GF_ACTION': (2, INT32), 'GF_MAX_HOR_DIST': (35.0, REAL32), 'GF_MAX_VER_DIST': (3.5, REAL32),
    'RTL_RETURN_ALT': (3.0, REAL32), 'COM_OF_LOSS_T': (1.0, REAL32),
    'COM_OBL_RC_ACT': (5, INT32), 'BAT_CRIT_THR': (0.07, REAL32), 'COM_LOW_BAT_ACT': (3, INT32),
}


class FakePx4:

    def __init__(self, url, clock=time.monotonic, altitude_m=1.8, armed=True, battery=80.0,
                 offboard_loss_timeout_s=1.0, gps_fix=3, gps_satellites=10):
        self.conn = mavutil.mavlink_connection(url, source_system=1, source_component=1)
        self.clock = clock
        self.armed = armed
        self.mode = POSCTL
        self.north, self.east, self.down = 0.0, 0.0, -altitude_m
        self.v_north = self.v_east = self.v_down = 0.0
        self.yaw = 0.0
        self.yaw_rate = 0.0
        self.battery = battery
        self.gps_fix = gps_fix
        self.gps_satellites = gps_satellites
        self.offboard_loss_timeout_s = offboard_loss_timeout_s
        self.setpoint = None
        self.setpoint_time = None
        self.mode_commands = []
        self.status_texts = []
        self.heartbeats_enabled = True
        self.link_down = False
        self.inject_gcs_heartbeat = False
        self.rtl_altitude_m = 15.0
        self.params = dict(SAFE_PARAMS)
        self.disturbance = (0.0, 0.0, 0.0)
        self._next_send = {}
        self.gcs = mavlink.MAVLink(self.conn, srcSystem=255, srcComponent=190)

    # ------------------------------------------------------------------ helpers
    @property
    def mode_name(self):
        return px4_mode_name(*self.mode)

    @property
    def altitude(self):
        return -self.down

    def setpoints_streaming(self, now):
        return self.setpoint_time is not None and now - self.setpoint_time < 0.5

    def pilot_set_mode(self, name):
        """Mode switch from the RC/QGC side (bypasses COMMAND_LONG)."""
        now = self.clock()
        if PX4_MODES[name] == OFFBOARD and not self.setpoints_streaming(now):
            return False
        self.mode = PX4_MODES[name]
        return True

    def _due(self, key, rate_hz, now):
        if now >= self._next_send.get(key, 0.0):
            self._next_send[key] = now + 1.0 / rate_hz
            return True
        return False

    # ------------------------------------------------------------------ receive
    def _receive(self, now):
        while True:
            msg = self.conn.recv_match(blocking=False)
            if msg is None:
                return
            if self.link_down:
                continue
            kind = msg.get_type()
            if kind == 'SET_POSITION_TARGET_LOCAL_NED' and msg.target_system in (0, 1):
                self.setpoint = msg
                self.setpoint_time = now
            elif kind == 'COMMAND_LONG' and msg.target_system in (0, 1):
                self._command(msg, now)
            elif kind == 'PARAM_REQUEST_READ' and msg.target_system in (0, 1):
                self._param_value(msg.param_id)
            elif kind == 'STATUSTEXT':
                self.status_texts.append(msg.text)

    def _param_value(self, name):
        if name not in self.params:
            return
        value, param_type = self.params[name]
        # PX4 "bytewise" encoding: int32 bit pattern carried in the float field.
        wire = (struct.unpack('<f', struct.pack('<i', int(value)))[0] if param_type == INT32
                else float(value))
        index = sorted(self.params).index(name)
        self.conn.mav.param_value_send(name.encode('ascii'), wire, param_type,
                                       len(self.params), index)

    def _command(self, msg, now):
        result = mavlink.MAV_RESULT_ACCEPTED
        if msg.command == mavlink.MAV_CMD_DO_SET_MODE:
            self.mode_commands.append((msg.param1, msg.param2, msg.param3))
            valid = 0.0 <= msg.param2 <= 255.0 and 0.0 <= msg.param3 <= 255.0
            wanted = (int(msg.param2), int(msg.param3)) if valid else None
            known = wanted is not None and px4_mode_name(*wanted) in PX4_MODES
            if not (int(msg.param1) & mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) or not known:
                result = mavlink.MAV_RESULT_DENIED
            elif wanted == OFFBOARD and not self.setpoints_streaming(now):
                result = mavlink.MAV_RESULT_DENIED
            else:
                self.mode = wanted
        elif msg.command != mavlink.MAV_CMD_SET_MESSAGE_INTERVAL:
            result = mavlink.MAV_RESULT_UNSUPPORTED
        self.conn.mav.command_ack_send(msg.command, result)

    # ------------------------------------------------------------------ dynamics
    def _velocity_target(self, now):
        if self.mode == OFFBOARD:
            if not self.setpoints_streaming(now) and (
                    self.setpoint_time is None
                    or now - self.setpoint_time > self.offboard_loss_timeout_s):
                self.mode = POSCTL
                return 0.0, 0.0, 0.0, 0.0
            sp = self.setpoint
            if sp.coordinate_frame == mavlink.MAV_FRAME_BODY_NED:
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                return c * sp.vx - s * sp.vy, s * sp.vx + c * sp.vy, sp.vz, sp.yaw_rate
            if sp.coordinate_frame == mavlink.MAV_FRAME_LOCAL_NED:
                vn = max(-2.0, min(2.0, 1.0 * (sp.x - self.north)))
                ve = max(-2.0, min(2.0, 1.0 * (sp.y - self.east)))
                vd = max(-1.0, min(1.0, 1.0 * (sp.z - self.down)))
                yaw_error = math.atan2(math.sin(sp.yaw - self.yaw), math.cos(sp.yaw - self.yaw))
                return vn, ve, vd, 1.5 * yaw_error
        if self.mode == PX4_MODES['LAND']:
            return 0.0, 0.0, 0.5, 0.0
        if self.mode == PX4_MODES['RTL']:
            if self.altitude < self.rtl_altitude_m - 0.2:
                return 0.0, 0.0, -3.0, 0.0
            distance = math.hypot(self.north, self.east)
            if distance > 0.5:
                return -3.0 * self.north / distance, -3.0 * self.east / distance, 0.0, 0.0
        return 0.0, 0.0, 0.0, 0.0

    def step(self, dt):
        now = self.clock()
        self._receive(now)
        if self.armed:
            vn, ve, vd, yaw_rate = self._velocity_target(now)
            vn += self.disturbance[0]
            ve += self.disturbance[1]
            vd += self.disturbance[2]
            alpha = min(1.0, dt / 0.3)
            self.v_north += alpha * (vn - self.v_north)
            self.v_east += alpha * (ve - self.v_east)
            self.v_down += alpha * (vd - self.v_down)
            self.yaw_rate = yaw_rate
            self.north += self.v_north * dt
            self.east += self.v_east * dt
            self.down = min(0.0, self.down + self.v_down * dt)
            self.yaw = math.atan2(math.sin(self.yaw + yaw_rate * dt),
                                  math.cos(self.yaw + yaw_rate * dt))
            if self.down >= 0.0 and self.mode == PX4_MODES['LAND']:
                self.armed = False
        self._send(now)

    # ------------------------------------------------------------------ telemetry
    def _send(self, now):
        if self.link_down:
            return
        mav = self.conn.mav
        boot_ms = int(now * 1000) & 0xFFFFFFFF
        if self.heartbeats_enabled and self._due('hb', 1.0, now):
            base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (
                mavlink.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            custom = (self.mode[0] << 16) | (self.mode[1] << 24)
            mav.heartbeat_send(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_PX4, base,
                               custom, mavlink.MAV_STATE_ACTIVE)
            if self.inject_gcs_heartbeat:
                self.gcs.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID,
                                        192, 0, mavlink.MAV_STATE_ACTIVE)
        if not self.heartbeats_enabled:
            return
        if self._due('pos', 20.0, now):
            mav.local_position_ned_send(boot_ms, self.north, self.east, self.down,
                                        self.v_north, self.v_east, self.v_down)
            mav.attitude_send(boot_ms, 0.0, 0.0, self.yaw, 0.0, 0.0, self.yaw_rate)
        if self._due('slow', 1.0, now):
            mav.home_position_send(0, 0, 0, 0.0, 0.0, 0.0, [1, 0, 0, 0], 0.0, 0.0, 0.0)
            remaining = -1 if self.battery is None else int(self.battery)
            mav.sys_status_send(0, 0, 0, 0, 16000, -1, remaining, 0, 0, 0, 0, 0, 0)
            mav.gps_raw_int_send(0, self.gps_fix, 0, 0, 0, 65535, 65535, 0, 65535,
                                 self.gps_satellites)
            landed = (mavlink.MAV_LANDED_STATE_IN_AIR if self.altitude > 0.1
                      else mavlink.MAV_LANDED_STATE_ON_GROUND)
            mav.extended_sys_state_send(0, landed)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--url', default='udpout:127.0.0.1:14540',
                        help='where drone_control listens (default %(default)s)')
    parser.add_argument('--altitude', type=float, default=1.8, help='start altitude (m)')
    parser.add_argument('--battery', type=float, default=80.0, help='battery percent')
    parser.add_argument('--auto-offboard', type=float, default=0.0, metavar='SECONDS',
                        help='switch to OFFBOARD this long after setpoints start (0 = never)')
    parser.add_argument('--gcs-heartbeat', action='store_true',
                        help='also emit a QGC-style GCS heartbeat (sysid 255, armed flag)')
    args, _ = parser.parse_known_args()

    sim = FakePx4(args.url, altitude_m=args.altitude, battery=args.battery)
    sim.inject_gcs_heartbeat = args.gcs_heartbeat
    print(f'fake_px4: armed, {sim.mode_name}, {args.altitude:.1f} m, sending to {args.url}')
    try:
        _run(sim, args.auto_offboard)
    except KeyboardInterrupt:
        print('fake_px4: stopped')


def _run(sim, auto_offboard_s):
    stream_start = None
    last_print = 0.0
    last = time.monotonic()
    while True:
        time.sleep(0.02)
        now = time.monotonic()
        sim.step(now - last)
        last = now
        if sim.setpoints_streaming(now):
            stream_start = stream_start or now
            engage = auto_offboard_s and sim.mode == POSCTL
            if engage and now - stream_start > auto_offboard_s:
                if sim.pilot_set_mode('OFFBOARD'):
                    print('fake_px4: pilot engaged OFFBOARD')
        if now - last_print > 1.0:
            last_print = now
            print(f'fake_px4: {sim.mode_name:9s} N={sim.north:6.2f} E={sim.east:6.2f} '
                  f'alt={sim.altitude:4.2f} yaw={math.degrees(sim.yaw):6.1f}deg '
                  f'mode_cmds={len(sim.mode_commands)}', flush=True)


if __name__ == '__main__':
    main()
