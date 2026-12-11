"""Nœud ROS 2 du petit drone : relie MiniMissionStateMachine au MAVROS du petit drone.

Entrées : /mavros/rc/out (verrou de soute d'isep_vtol), /mavros/global_position/* (isep_vtol),
          <mini_ns>/state, <mini_ns>/global_position/*, <mini_ns>/local_position/velocity_local,
          <mini_ns>/local_position/pose (cap), /isep_mini/lidar/scan (obstacles), /isep_mini/person
Sorties : /isep_mini/mission_state, <mini_ns>/setpoint_raw/global (positions),
          <mini_ns>/setpoint_raw/local (vitesses, en TRANSIT), service <mini_ns>/set_mode
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import GlobalPositionTarget, PositionTarget, RCOut, State as MavState
from mavros_msgs.srv import SetMode, StreamRate
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, NavSatFix
from std_msgs.msg import Float64

from isep_interfaces.msg import MissionState, Target
from isep_mission.mini_state_machine import MiniConfig, MiniInputs, MiniMissionStateMachine

M_PER_DEG_LAT = 111320.0


class LocalFrame:
    """Plan tangent au point de départ commun : x est, y nord (m)."""

    def __init__(self, lat0: float, lon0: float):
        self.lat0, self.lon0 = lat0, lon0
        self.m_per_deg_lon = M_PER_DEG_LAT * math.cos(math.radians(lat0))

    def to_xy(self, lat, lon):
        return (lon - self.lon0) * self.m_per_deg_lon, (lat - self.lat0) * M_PER_DEG_LAT

    def to_latlon(self, x, y):
        return self.lat0 + y / M_PER_DEG_LAT, self.lon0 + x / self.m_per_deg_lon


class MiniMissionNode(Node):
    def __init__(self):
        super().__init__("mini_mission")
        self.declare_parameter("home_lat", -35.363262)
        self.declare_parameter("home_lon", 149.165237)
        self.declare_parameter("person_lat", 0.0)       # position signalée (approximative)
        self.declare_parameter("person_lon", 0.0)
        self.declare_parameter("cruise_alt_m", 2.0)
        self.declare_parameter("join_below_m", 2.0)
        self.declare_parameter("release_servo", 13)
        self.declare_parameter("release_threshold_pwm", 1500)
        self.declare_parameter("person_min_confidence", 0.5)
        self.declare_parameter("vtol_ns", "/mavros")
        self.declare_parameter("mini_ns", "/mini/mavros")
        self.declare_parameter("scan_topic", "/isep_mini/lidar/scan")
        self.declare_parameter("obstacle_min_range_m", 0.6)    # plus près : la soute, pas un obstacle

        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.frame = LocalFrame(g("home_lat"), g("home_lon"))
        cfg = MiniConfig(person_xy=self.frame.to_xy(g("person_lat"), g("person_lon")),
                         cruise_alt_m=g("cruise_alt_m"), join_below_m=g("join_below_m"))
        self.sm = MiniMissionStateMachine(cfg)
        self.servo = int(g("release_servo"))
        self.threshold = int(g("release_threshold_pwm"))

        self.released = False
        self.mav = MavState()
        self.mini_fix = self.mini_alt = None
        self.vz = 0.0
        self.vtol_fix = self.vtol_alt = None
        self.person_seen = False
        self.person_stamp = -1e9            # réception de la dernière détection
        self.yaw = None                     # cap du petit drone, ENU (rad)
        self.scan = None
        self.streams_ok = False

        vtol, mini = g("vtol_ns"), g("mini_ns")
        q = qos_profile_sensor_data
        self.create_subscription(RCOut, f"{vtol}/rc/out", self._on_rc_out, 10)
        self.create_subscription(NavSatFix, f"{vtol}/global_position/global", self._set("vtol_fix"), q)
        self.create_subscription(Float64, f"{vtol}/global_position/rel_alt", self._set("vtol_alt", True), q)
        self.create_subscription(MavState, f"{mini}/state", self._set("mav"), 10)
        self.create_subscription(NavSatFix, f"{mini}/global_position/global", self._set("mini_fix"), q)
        self.create_subscription(Float64, f"{mini}/global_position/rel_alt", self._set("mini_alt", True), q)
        self.create_subscription(TwistStamped, f"{mini}/local_position/velocity_local", self._on_vel, q)
        self.create_subscription(Target, "/isep_mini/person", self._on_person, 10)
        self.create_subscription(PoseStamped, f"{mini}/local_position/pose", self._on_pose, q)
        self.create_subscription(LaserScan, g("scan_topic"), self._set("scan"), q)
        self.pub_vel = self.create_publisher(PositionTarget, f"{mini}/setpoint_raw/local", 10)
        self.pub_sp = self.create_publisher(GlobalPositionTarget, f"{mini}/setpoint_raw/global", 10)
        self.pub_state = self.create_publisher(MissionState, "/isep_mini/mission_state", 10)
        self.cli_mode = self.create_client(SetMode, f"{mini}/set_mode")
        self.cli_rate = self.create_client(StreamRate, f"{mini}/set_stream_rate")
        self.create_timer(0.1, self._tick)
        self.get_logger().info(f"petit drone : personne signalée en {cfg.person_xy[0]:.0f} m E, "
                               f"{cfg.person_xy[1]:.0f} m N du départ ; en attente du largage")

    # --- entrées ---
    def _set(self, attr, data=False):
        def cb(msg):
            setattr(self, attr, msg.data if data else msg)
        return cb

    def _on_rc_out(self, msg):
        if len(msg.channels) >= self.servo and msg.channels[self.servo - 1] >= self.threshold:
            self.released = True

    def _on_pose(self, msg):
        q = msg.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def _obstacles(self, pos):
        """Points vus par le LiDAR, dans le repère local (x est, y nord). Un point sur 4 suffit."""
        s = self.scan
        if s is None or pos is None or self.yaw is None:
            return []
        rmin = max(s.range_min, self.get_parameter("obstacle_min_range_m").value)
        pts = []
        for k in range(0, len(s.ranges), 4):
            r = s.ranges[k]
            if math.isfinite(r) and rmin <= r <= s.range_max:
                a = self.yaw + s.angle_min + k * s.angle_increment
                pts.append((pos[0] + r * math.cos(a), pos[1] + r * math.sin(a)))
        return pts

    def _on_vel(self, msg):
        self.vz = msg.twist.linear.z

    def _on_person(self, msg):
        self.person_seen = msg.detected and msg.confidence >= self.get_parameter("person_min_confidence").value
        self.person_stamp = self.get_clock().now().nanoseconds * 1e-9

    def _pos(self, fix, alt):
        if fix is None or alt is None:
            return None
        x, y = self.frame.to_xy(fix.latitude, fix.longitude)
        return (x, y, alt)

    # --- boucle ---
    def _tick(self):
        if self.mav.connected and not self.streams_ok and self.cli_rate.service_is_ready():
            # le SITL n'envoie rien sur SERIAL2 tant qu'on ne demande pas de flux
            self.streams_ok = True
            self.cli_rate.call_async(StreamRate.Request(stream_id=0, message_rate=10, on_off=True))
        now = self.get_clock().now().nanoseconds * 1e-9
        pos = self._pos(self.mini_fix, self.mini_alt)
        i = MiniInputs(now=now, released=self.released, connected=self.mav.connected, armed=self.mav.armed,
                       mode=self.mav.mode, pos=pos, vz=self.vz, obstacles=self._obstacles(pos),
                       vtol_pos=self._pos(self.vtol_fix, self.vtol_alt),
                       person_seen=self.person_seen and now - self.person_stamp < 0.5)
        if i.pos is None and self.sm.state.value not in ("WAIT_RELEASE", "STABILIZE"):
            return
        for action in self.sm.step(i):
            self._execute(action)
        out = MissionState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.state = self.sm.state.value
        out.detail = self.sm.detail
        self.pub_state.publish(out)

    def _execute(self, action):
        kind = action[0]
        if kind == "log":
            self.get_logger().info(action[1])
        elif kind == "person_found":
            lat, lon = self.frame.to_latlon(*action[1])
            self.get_logger().info(f"PERSONNE TROUVÉE près de {lat:.6f}, {lon:.6f}")
        elif kind == "set_mode":
            if self.cli_mode.service_is_ready():
                self.cli_mode.call_async(SetMode.Request(custom_mode=action[1]))
        elif kind == "velocity":
            (vx, vy, vz), yaw = action[1], action[2]
            sp = PositionTarget()
            sp.header.stamp = self.get_clock().now().to_msg()
            sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED       # MAVROS convertit ENU -> NED
            sp.type_mask = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ
                            | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
                            | PositionTarget.IGNORE_YAW_RATE)
            if yaw is None:
                sp.type_mask |= PositionTarget.IGNORE_YAW
            else:
                sp.yaw = float(yaw)
            sp.velocity.x, sp.velocity.y, sp.velocity.z = float(vx), float(vy), float(vz)
            self.pub_vel.publish(sp)
        elif kind == "goto":
            (x, y, z), yaw = action[1], action[2]
            lat, lon = self.frame.to_latlon(x, y)
            sp = GlobalPositionTarget()
            sp.header.stamp = self.get_clock().now().to_msg()
            sp.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
            sp.type_mask = (GlobalPositionTarget.IGNORE_VX | GlobalPositionTarget.IGNORE_VY
                            | GlobalPositionTarget.IGNORE_VZ | GlobalPositionTarget.IGNORE_AFX
                            | GlobalPositionTarget.IGNORE_AFY | GlobalPositionTarget.IGNORE_AFZ
                            | GlobalPositionTarget.IGNORE_YAW_RATE)
            if yaw is None:
                sp.type_mask |= GlobalPositionTarget.IGNORE_YAW
            else:
                sp.yaw = float(yaw)             # ENU, converti en NED par MAVROS
            sp.latitude, sp.longitude, sp.altitude = lat, lon, float(z)
            self.pub_sp.publish(sp)


def main(args=None):
    rclpy.init(args=args)
    node = MiniMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
