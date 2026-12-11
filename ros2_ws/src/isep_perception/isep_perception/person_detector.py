"""Nœud ROS 2 : caméra avant du petit drone -> isep_interfaces/Target (personne au gilet orange)."""
import os

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from isep_interfaces.msg import Target
from isep_perception.detector import detect_person


class PersonDetector(Node):
    def __init__(self):
        super().__init__("person_detector")
        self.declare_parameter("image_topic", "/isep_mini/camera/image")
        self.declare_parameter("output_topic", "/isep_mini/person")
        self.declare_parameter("min_area_ratio", 5e-5)
        # dossier où enregistrer l'image de chaque nouvelle détection (vide : rien), pour vérifier
        # après coup ce que la caméra a pris pour une personne
        self.declare_parameter("snapshot_dir", "")
        self.was_detected = False
        self.n_snap = 0
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Target, self.get_parameter("output_topic").value, 10)
        self.create_subscription(Image, self.get_parameter("image_topic").value, self._on_image,
                                 qos_profile_sensor_data)

    def _on_image(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        d = detect_person(bgr, self.get_parameter("min_area_ratio").value)
        self.pub.publish(Target(header=msg.header, detected=d.detected, confidence=d.confidence,
                                u=d.u, v=d.v, area_ratio=d.area_ratio))
        snap_dir = self.get_parameter("snapshot_dir").value
        if d.detected and not self.was_detected and snap_dir:
            h, w = bgr.shape[:2]
            cv2.circle(bgr, (int((d.u + 1) * w / 2), int((d.v + 1) * h / 2)), 12, (255, 0, 255), 1)
            os.makedirs(snap_dir, exist_ok=True)
            path = os.path.join(snap_dir, f"personne_{self.n_snap:03d}.png")
            cv2.imwrite(path, bgr)
            self.n_snap += 1
            self.get_logger().info(f"détection (surface {d.area_ratio:.1e}, confiance {d.confidence:.2f}) : {path}")
        self.was_detected = d.detected


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
