"""Nœud ROS 2 : LiDAR 360° du petit drone -> MAVROS (OBSTACLE_DISTANCE) -> évitement d'ArduCopter."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from isep_perception.proximity import N_SECTORS, SECTOR_DEG, to_cw_sectors


class ProximityBridge(Node):
    def __init__(self):
        super().__init__("proximity_bridge")
        self.declare_parameter("input_topic", "/isep_mini/lidar/scan")
        self.declare_parameter("output_topic", "/mini/mavros/obstacle/send")
        # Plus près : les parois de la soute d'isep_vtol (0,2 m), pas un obstacle à éviter. Sans ce
        # filtre, ArduCopter refuse l'armement au largage (« PreArm: Proximity ... want > 0.6m »).
        self.declare_parameter("min_range_m", 0.6)
        self.pub = self.create_publisher(LaserScan, self.get_parameter("output_topic").value, 10)
        self.create_subscription(LaserScan, self.get_parameter("input_topic").value, self._on_scan,
                                 qos_profile_sensor_data)

    def _on_scan(self, scan):
        out = LaserScan()
        out.header = scan.header
        out.angle_min = 0.0
        out.angle_increment = math.radians(SECTOR_DEG)
        out.angle_max = out.angle_increment * (N_SECTORS - 1)
        out.range_min = max(scan.range_min, self.get_parameter("min_range_m").value)
        out.range_max = scan.range_max
        out.ranges = to_cw_sectors(scan.ranges, scan.angle_min, scan.angle_increment,
                                   out.range_min, scan.range_max)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ProximityBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
