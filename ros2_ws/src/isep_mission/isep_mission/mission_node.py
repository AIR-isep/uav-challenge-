"""Nœud ROS 2 de mission : relie la machine à états à ArduPilot via MAVROS.

Entrées : /mavros/state, /mavros/extended_state, /mavros/global_position/rel_alt,
          /mavros/local_position/velocity_local, /isep/target, service /isep/start
Sorties : /isep/mission_state, services MAVROS (mission/push, set_mode, cmd/arming, cmd/command)
"""
from __future__ import annotations

import math
import subprocess
import threading

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from mavros_msgs.msg import ExtendedState, State as MavState, StatusText, Waypoint
from mavros_msgs.srv import CommandBool, CommandLong, MessageInterval, SetMode, WaypointPush

from isep_interfaces.msg import MissionState, Target
from isep_mission.state_machine import Config, Inputs, MissionStateMachine
from isep_mission.wpl import load_wpl

MAV_CMD_DO_SET_SERVO = 183
# ArduPlane n'envoie EXTENDED_SYS_STATE (vtol_state, landed_state) dans aucun flux par défaut :
# sans lui, vtol_state reste UNDEFINED et le petit drone n'est jamais largué.
MSG_EXTENDED_SYS_STATE = 245
MINI_ARM_TIMEOUT_S = 15.0
EXTENDED_STATE_RATE_HZ = 5.0


class MissionNode(Node):
    def __init__(self):
        super().__init__("isep_mission")
        self.declare_parameter("mission_file", "")
        self.declare_parameter("drop_servo", 12)
        self.declare_parameter("drop_pwm", 1900)
        self.declare_parameter("drop_enabled", True)
        self.declare_parameter("target_min_confidence", 0.6)
        # largage du petit drone (soute ventrale) en stationnaire
        self.declare_parameter("release_enabled", True)
        self.declare_parameter("release_servo", 13)
        self.declare_parameter("release_pwm", 1900)
        self.declare_parameter("release_min_alt_m", 10.0)
        self.declare_parameter("release_stable_s", 3.0)
        # liaison MAVLink vers le petit drone : s'il est donné, le petit drone (désarmé en soute)
        # est mis en THROW et armé AVANT l'ouverture de la soute ; sinon la soute s'ouvre directement
        # départ automatique, sans /isep/start : quand l'EKF utilise le GPS (message de
        # l'autopilote « EKF3 IMUx is using GPS »), plus auto_start_delay_s de marge
        self.declare_parameter("auto_start", False)
        self.declare_parameter("auto_start_delay_s", 10.0)
        self.declare_parameter("mini_url", "")
        self.declare_parameter("mini_arm_script", "")
        self.declare_parameter("mavros_ns", "/mavros")

        ns = self.get_parameter("mavros_ns").value
        cfg = Config(
            drop_enabled=self.get_parameter("drop_enabled").value,
            target_min_confidence=self.get_parameter("target_min_confidence").value,
            release_enabled=self.get_parameter("release_enabled").value,
            release_min_alt_m=self.get_parameter("release_min_alt_m").value,
            release_stable_s=self.get_parameter("release_stable_s").value,
        )
        self.sm = MissionStateMachine(config=cfg)
        self.mav = MavState()
        self.landed = True
        self.vtol_state = ExtendedState.VTOL_STATE_UNDEFINED
        self.rel_alt = 0.0
        self.speed_h = 0.0
        self.speed_v = 0.0
        self.target = Target()
        self.start_requested = False
        self.upload_ok = None
        self.ext_state_requested = False   # demande envoyée et acceptée
        self._open_bay = False             # posé par le fil d'armement du petit drone
        self._ext_state_pending = False
        self._gps_ok_since = None          # temps de la simulation
        self._auto_started = False

        self.create_subscription(MavState, f"{ns}/state", self._on_state, 10)
        self.create_subscription(ExtendedState, f"{ns}/extended_state", self._on_ext, 10)
        self.create_subscription(Float64, f"{ns}/global_position/rel_alt", self._on_rel_alt, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, f"{ns}/local_position/velocity_local", self._on_vel,
                                 qos_profile_sensor_data)
        self.create_subscription(Target, "/isep/target", self._on_target, 10)
        self.create_subscription(StatusText, f"{ns}/statustext/recv", self._on_statustext,
                                 qos_profile_sensor_data)    # MAVROS publie en best effort
        self.pub = self.create_publisher(MissionState, "/isep/mission_state", 10)
        self.create_service(Trigger, "/isep/start", self._on_start)

        self.cli_push = self.create_client(WaypointPush, f"{ns}/mission/push")
        self.cli_mode = self.create_client(SetMode, f"{ns}/set_mode")
        self.cli_arm = self.create_client(CommandBool, f"{ns}/cmd/arming")
        self.cli_cmd = self.create_client(CommandLong, f"{ns}/cmd/command")
        self.cli_interval = self.create_client(MessageInterval, f"{ns}/set_message_interval")

        self.create_timer(0.2, self._tick)
        self.get_logger().info("prêt ; lancer la mission avec : ros2 service call /isep/start std_srvs/srv/Trigger")

    # --- entrées -------------------------------------------------------
    def _on_state(self, msg):
        self.mav = msg

    def _on_ext(self, msg):
        self.landed = msg.landed_state == ExtendedState.LANDED_STATE_ON_GROUND
        self.vtol_state = msg.vtol_state

    def _on_rel_alt(self, msg):
        self.rel_alt = msg.data

    def _on_vel(self, msg):
        v = msg.twist.linear     # repère ENU
        self.speed_h = math.hypot(v.x, v.y)
        self.speed_v = v.z

    def _on_target(self, msg):
        self.target = msg

    def _on_statustext(self, msg):
        if (self.get_parameter("auto_start").value and self._gps_ok_since is None
                and "is using GPS" in msg.text):
            self._gps_ok_since = self.get_clock().now().nanoseconds * 1e-9
            d = self.get_parameter("auto_start_delay_s").value
            self.get_logger().info(f"EKF sur GPS : départ automatique dans {d:.0f} s")

    def _on_start(self, _req, resp):
        self.start_requested = True
        resp.success = True
        resp.message = f"demande enregistrée (état actuel : {self.sm.state.value})"
        return resp

    # --- boucle --------------------------------------------------------
    def _tick(self):
        if self._open_bay:
            self._open_bay = False
            self._send_release_servo()
        if self.mav.connected and not self.ext_state_requested:
            self._request_extended_state()
        now = self.get_clock().now().nanoseconds * 1e-9
        if (self._gps_ok_since is not None and not self._auto_started and self.mav.connected
                and now - self._gps_ok_since >= self.get_parameter("auto_start_delay_s").value):
            self._auto_started = True
            self.start_requested = True
            self.get_logger().info("départ automatique")
        inputs = Inputs(
            now=now, connected=self.mav.connected, armed=self.mav.armed, mode=self.mav.mode,
            landed=self.landed, start_requested=self.start_requested,
            mission_upload_ok=self.upload_ok, target_detected=self.target.detected,
            target_confidence=self.target.confidence, vtol_state=self.vtol_state,
            rel_alt_m=self.rel_alt, speed_h_ms=self.speed_h, speed_v_ms=self.speed_v,
        )
        self.start_requested = False
        for action in self.sm.step(inputs):
            self._execute(action)
        out = MissionState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.state = self.sm.state.value
        out.detail = self.sm.detail
        self.pub.publish(out)

    def _execute(self, action):
        kind = action[0]
        if kind == "log":
            self.get_logger().info(action[1])
        elif kind == "upload_mission":
            self._upload_mission()
        elif kind == "set_mode":
            self._call(self.cli_mode, SetMode.Request(custom_mode=action[1]), "set_mode")
        elif kind == "arm":
            self._call(self.cli_arm, CommandBool.Request(value=action[1]), "arming")
        elif kind == "drop":
            req = CommandLong.Request(command=MAV_CMD_DO_SET_SERVO,
                                      param1=float(self.get_parameter("drop_servo").value),
                                      param2=float(self.get_parameter("drop_pwm").value))
            self._call(self.cli_cmd, req, "largage")
        elif kind == "release_mini":
            url = self.get_parameter("mini_url").value
            if url:
                threading.Thread(target=self._arm_mini, args=(url,), daemon=True).start()
            else:
                self._send_release_servo()

    def _send_release_servo(self):
        req = CommandLong.Request(command=MAV_CMD_DO_SET_SERVO,
                                  param1=float(self.get_parameter("release_servo").value),
                                  param2=float(self.get_parameter("release_pwm").value))
        self._call(self.cli_cmd, req, "largage du petit drone")
        self.get_logger().info("soute ouverte")

    def _arm_mini(self, url: str):
        """Fil séparé : petit drone en THROW et armé (moteurs arrêtés), puis ouverture de la soute.

        L'armement passe par mini_throw_ready.py, lancé avec le python3 du PATH (celui du venv
        ArduPilot, qui a pymavlink ; le python des nœuds ROS ne l'a pas)."""
        log = self.get_logger()
        script = self.get_parameter("mini_arm_script").value
        cmd = ["python3", script, "--master", url, "--timeout", str(MINI_ARM_TIMEOUT_S)]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=MINI_ARM_TIMEOUT_S + 40)
        except (OSError, subprocess.TimeoutExpired) as e:
            log.error(f"armement du petit drone impossible ({e}) : soute laissée fermée")
            return
        for line in (res.stdout + res.stderr).splitlines():
            log.info(f"petit drone : {line}")
        if res.returncode != 0:
            log.error("petit drone non armé en THROW : soute laissée fermée")
            return
        self._open_bay = True

    def _request_extended_state(self):
        if self._ext_state_pending or not self.cli_interval.service_is_ready():
            return
        self._ext_state_pending = True

        def done(fut):
            self._ext_state_pending = False
            res = fut.result()
            self.ext_state_requested = bool(res and res.success)
            if self.ext_state_requested:
                self.get_logger().info(f"EXTENDED_SYS_STATE demandé à {EXTENDED_STATE_RATE_HZ:g} Hz")

        req = MessageInterval.Request(message_id=MSG_EXTENDED_SYS_STATE, message_rate=EXTENDED_STATE_RATE_HZ)
        self.cli_interval.call_async(req).add_done_callback(done)

    def _upload_mission(self):
        self.upload_ok = None
        path = self.get_parameter("mission_file").value
        try:
            items = load_wpl(path)
        except (OSError, ValueError) as e:
            self.get_logger().error(f"mission illisible ({path}) : {e}")
            self.upload_ok = False
            return
        req = WaypointPush.Request(start_index=0)
        for it in items:
            wp = Waypoint(frame=it.frame, command=it.command, is_current=it.current,
                          autocontinue=it.autocontinue, param1=it.param1, param2=it.param2,
                          param3=it.param3, param4=it.param4, x_lat=it.lat, y_long=it.lon, z_alt=it.alt)
            req.waypoints.append(wp)

        def done(fut):
            res = fut.result()
            self.upload_ok = bool(res and res.success)
            self.get_logger().info(f"mission envoyée : {len(items)} points, succès={self.upload_ok}")

        self._call(self.cli_push, req, "mission/push", done)

    def _call(self, client, req, label, on_done=None):
        if not client.service_is_ready():
            self.get_logger().warn(f"service {label} indisponible (MAVROS lancé ?)")
            if label == "mission/push":
                self.upload_ok = False
            return
        fut = client.call_async(req)
        if on_done:
            fut.add_done_callback(on_done)


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
