"""LiDAR 2D (convention ROS) -> secteurs d'obstacles au format attendu par ArduPilot.

Sans dépendance ROS (testable). MAVROS (plugin obstacle, topic ~/send) recopie un LaserScan
tel quel dans OBSTACLE_DISTANCE : angle_offset = angle_min, incrément supposé dans le sens
HORAIRE depuis l'avant (repère FRD), 72 distances au plus. Un balayage ROS tourne dans le sens
TRIGONOMÉTRIQUE (gauche positive) : envoyé tel quel, ArduPilot verrait à droite les obstacles
de gauche. On regroupe donc les mesures en 72 secteurs de 5°, comptés dans le sens horaire,
en gardant la plus courte distance de chaque secteur.
"""
from __future__ import annotations

import math

N_SECTORS = 72
SECTOR_DEG = 360.0 / N_SECTORS


def to_cw_sectors(ranges, angle_min: float, angle_increment: float,
                  range_min: float, range_max: float) -> list[float]:
    """Distances (m) par secteur ; secteur j centré à j x 5° dans le sens horaire depuis l'avant.
    inf = rien de mesuré dans le secteur."""
    out = [math.inf] * N_SECTORS
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        ccw_deg = math.degrees(angle_min + i * angle_increment)
        j = int(round((-ccw_deg) / SECTOR_DEG)) % N_SECTORS
        out[j] = min(out[j], r)
    return out
