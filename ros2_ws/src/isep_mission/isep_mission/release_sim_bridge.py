"""Simulation seulement : ouverture du verrou de soute (sortie servo) -> largage dans Gazebo.

Surveille la sortie servo du verrou sur /mavros/rc/out. Dès qu'elle dépasse le seuil, publie
un std_msgs/Empty sur le topic de largage, ponté vers Gazebo (gz_bridge.yaml) : le plugin
DetachableJoint d'isep_vtol rompt alors la liaison avec isep_mini.

Le largage passe ainsi par la même sortie que sur le vrai drone, quel que soit l'émetteur de
l'ordre (isep_mission, mission ArduPilot avec DO_SET_SERVO, station sol).
"""
from __future__ import annotations

import rclpy
from mavros_msgs.msg import RCOut
from rclpy.node import Node
from std_msgs.msg import Empty


class ReleaseSimBridge(Node):
    def __init__(self):
        super().__init__("release_sim_bridge")
        self.declare_parameter("release_servo", 13)
        self.declare_parameter("open_threshold_pwm", 1500)
        self.declare_parameter("detach_topic", "/isep_vtol/release/detach")
        self.declare_parameter("mavros_ns", "/mavros")
        self.servo = int(self.get_parameter("release_servo").value)
        self.threshold = int(self.get_parameter("open_threshold_pwm").value)
        self.released = False
        self.warned = False
        self.pub = self.create_publisher(Empty, self.get_parameter("detach_topic").value, 10)
        ns = self.get_parameter("mavros_ns").value
        self.create_subscription(RCOut, f"{ns}/rc/out", self._on_rc_out, 10)

    def _on_rc_out(self, msg):
        if self.released:
            return
        if len(msg.channels) < self.servo:
            if not self.warned:
                self.warned = True
                self.get_logger().warn(f"rc/out ne donne que {len(msg.channels)} sorties : "
                                       f"SERVO{self.servo} invisible (MAVLink 2 requis)")
            return
        pwm = msg.channels[self.servo - 1]
        if pwm >= self.threshold:
            self.released = True
            # quelques envois : le pont peut perdre le premier message
            for _ in range(3):
                self.pub.publish(Empty())
            self.get_logger().info(f"SERVO{self.servo} à {pwm} µs : petit drone libéré dans Gazebo")


def main(args=None):
    rclpy.init(args=args)
    node = ReleaseSimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
