"""
Vehicle: a thin pymavlink wrapper for ArduCopter in GUIDED mode.

This is the ONLY module that speaks raw MAVLink. Missions and the control loop
call high-level methods here (connect, set_mode, arm, takeoff, send velocity,
set servo) and never touch messages directly. The SAME class drives SITL and
the real Pixhawk - only the connection string differs (settings.connection_for).

Hard rules baked in (see CLAUDE.md):
  * Control is GUIDED + SET_POSITION_TARGET_LOCAL_NED velocity setpoints.
    NOT DroneKit. NOT the MAVSDK offboard plugin (PX4-only).
  * The caller MUST stream setpoints at >= 10 Hz. If the stream stops,
    ArduCopter brakes/holds per its failsafe params.
"""

import time

from pymavlink import mavutil

# type_mask bits for SET_POSITION_TARGET_LOCAL_NED. A SET bit means "ignore".
# Use velocity only: ignore position(0,1,2), accel(6,7,8), yaw(10), yaw_rate(11).
_IGNORE_VEL_ONLY = 0b0000111111000111
# Use velocity + yaw_rate: same as above but DO use yaw_rate (clear bit 11).
_IGNORE_VEL_YAWRATE = 0b0000011111000111


class Vehicle(object):

    def __init__(self, connection_string, baud=None,
                 target_system=1, target_component=1):
        self.connection_string = connection_string
        self.baud = baud
        self.target_system = target_system
        self.target_component = target_component
        self.master = None
        self._messages = {}  # message type name -> latest message
        self._last_heartbeat_time = None

    # --- connection --------------------------------------------------------
    def connect(self, timeout=30):
        """Open the link and block until the first heartbeat arrives."""
        if self.baud:
            self.master = mavutil.mavlink_connection(self.connection_string,
                                                     baud=self.baud)
        else:
            self.master = mavutil.mavlink_connection(self.connection_string)
        hb = self.master.wait_heartbeat(timeout=timeout)
        if hb is None:
            raise IOError("no heartbeat from %s within %ss"
                          % (self.connection_string, timeout))
        # Adopt the system/component we actually heard from.
        self.target_system = self.master.target_system
        self.target_component = self.master.target_component
        self._last_heartbeat_time = time.time()
        self.request_streams()
        return hb

    def request_streams(self, rate_hz=4):
        """Ask the FC to stream telemetry at rate_hz.

        Covers the case where SR2_* params are still at factory 0 (no
        telemetry to TELEM2).  Even if the params are already set this is
        harmless — the FC just honours the higher of the two rates.
        """
        for stream_id in [
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA2,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA3,
        ]:
            self.master.mav.request_data_stream_send(
                self.target_system, self.target_component,
                stream_id, rate_hz, 1)

    def close(self):
        if self.master is not None:
            self.master.close()
            self.master = None

    # --- telemetry ---------------------------------------------------------
    def pump(self):
        """Drain all pending messages into the cache (non-blocking).

        Call once per loop iteration before reading the getters below.
        """
        while True:
            msg = self.master.recv_match(blocking=False)
            if msg is None:
                break
            msg_type = msg.get_type()
            if msg_type == "BAD_DATA":
                continue
            self._messages[msg_type] = msg
            if msg_type == "HEARTBEAT":
                self._last_heartbeat_time = time.time()

    def get_message(self, name):
        """Latest cached message of a given type, or None."""
        return self._messages.get(name)

    def get_relative_altitude(self):
        """Altitude above home in meters (GLOBAL_POSITION_INT.relative_alt)."""
        msg = self._messages.get("GLOBAL_POSITION_INT")
        if msg is None:
            return None
        return msg.relative_alt / 1000.0

    def get_rangefinder(self):
        """Down rangefinder distance in meters (TF-Mini via the FC), or None.

        ArduPilot emits RANGEFINDER or DISTANCE_SENSOR when a rangefinder is configured.
        More accurate than relative_alt near the ground - prefer it for landing.
        """
        msg = self._messages.get("RANGEFINDER")
        if msg is not None:
            return msg.distance
        msg_ds = self._messages.get("DISTANCE_SENSOR")
        if msg_ds is not None:
            return msg_ds.current_distance / 100.0
        return None

    def is_armed(self):
        return bool(self.master.motors_armed())

    def heartbeat_age(self):
        """Seconds since last heartbeat, or None if never connected."""
        if self._last_heartbeat_time is None:
            return None
        return time.time() - self._last_heartbeat_time

    def is_link_stale(self, timeout_s=15.0):
        """True if the heartbeat is older than timeout_s."""
        age = self.heartbeat_age()
        if age is None:
            return False  # hasn't connected yet, don't trigger failsafe
        return age > timeout_s

    # --- mode / arming -----------------------------------------------------
    def set_mode(self, mode_name, timeout=10):
        """Switch flight mode by name (e.g. 'GUIDED', 'LAND') and confirm it."""
        mapping = self.master.mode_mapping()
        if mode_name not in mapping:
            raise ValueError("mode %r not available; have %s"
                             % (mode_name, sorted(mapping)))
        mode_id = mapping[mode_name]
        deadline = time.time() + timeout
        last_send = 0
        last_status = None
        while time.time() < deadline:
            now = time.time()
            if now - last_send > 1.0:
                self.master.set_mode(mode_id)
                last_send = now
            self.pump()
            st = self.get_message("STATUSTEXT")
            if st is not None:
                last_status = st.text.strip()
            hb = self.get_message("HEARTBEAT")
            if hb is not None and hb.custom_mode == mode_id:
                return True
            time.sleep(0.05)
        reason = (" (Pixhawk text: %s)" % last_status) if last_status else ""
        raise IOError("failed to enter mode %s within %ss%s" % (mode_name, timeout, reason))

    def arm(self, timeout=15):
        """Arm the motors. Raises if pre-arm checks block it past the timeout."""
        deadline = time.time() + timeout
        last_send = 0
        last_status = None
        while time.time() < deadline:
            now = time.time()
            if now - last_send > 1.0:
                self.master.mav.command_long_send(
                    self.target_system, self.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    1, 0, 0, 0, 0, 0, 0)
                last_send = now
            self.pump()
            st = self.get_message("STATUSTEXT")
            if st is not None:
                last_status = st.text.strip()
            if self.is_armed():
                return True
            time.sleep(0.05)
        reason = (" (Pixhawk text: %s)" % last_status) if last_status else ""
        raise IOError("arming timed out (check pre-arm: GPS/EKF/level/safety)%s" % reason)

    def disarm(self, timeout=15):
        deadline = time.time() + timeout
        last_send = 0
        last_status = None
        while time.time() < deadline:
            now = time.time()
            if now - last_send > 1.0:
                self.master.mav.command_long_send(
                    self.target_system, self.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    0, 0, 0, 0, 0, 0, 0)
                last_send = now
            self.pump()
            st = self.get_message("STATUSTEXT")
            if st is not None:
                last_status = st.text.strip()
            if not self.is_armed():
                return True
            time.sleep(0.05)
        reason = (" (Pixhawk text: %s)" % last_status) if last_status else ""
        raise IOError("disarm timed out%s" % reason)

    def takeoff(self, altitude_m):
        """GUIDED takeoff. Vehicle must already be in GUIDED and armed."""
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, altitude_m)

    def land(self):
        """Switch to LAND mode (used for normal end and abort/failsafe)."""
        self.set_mode("LAND")

    # --- velocity setpoints (stream these at >= 10 Hz) ---------------------
    def send_velocity_body(self, vx, vy, vz, yaw_rate=None):
        """Velocity setpoint in BODY frame (x fwd, y right, z down), m/s.

        Use this for camera/lidar corrections (forward, lateral, vertical).
        """
        mask, yaw_rate = self._vel_mask(yaw_rate)
        self.master.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms (ignored)
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            mask,
            0, 0, 0,        # x, y, z position (ignored)
            vx, vy, vz,     # velocity m/s
            0, 0, 0,        # acceleration (ignored)
            0, yaw_rate)    # yaw (ignored), yaw_rate

    @staticmethod
    def _vel_mask(yaw_rate):
        if yaw_rate is None:
            return _IGNORE_VEL_ONLY, 0.0
        return _IGNORE_VEL_YAWRATE, yaw_rate

    # --- payload -----------------------------------------------------------
    def set_servo(self, channel, pwm):
        """Drive a servo output (e.g. the MG90S payload latch)."""
        self.master.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO, 0,
            channel, pwm, 0, 0, 0, 0, 0)
