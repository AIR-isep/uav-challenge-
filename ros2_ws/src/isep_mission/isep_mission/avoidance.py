"""Évitement local des obstacles pour le petit drone, sans dépendance ROS (testable avec pytest).

Principe (proche du BendyRuler d'ArduPilot, en plus simple) : on part de la direction de la
destination, puis on essaie des écarts de plus en plus grands, alternativement d'un côté et de
l'autre (en commençant par le côté choisi au tour précédent, pour ne pas hésiter devant un
obstacle large). On garde la première direction dont le segment de lookahead_m est dégagé :
aucun obstacle à moins de margin_m du segment.
Obstacles : points (x, y) du repère local (x est, y nord), issus du LiDAR 360° à l'instant.

Le planificateur d'ArduCopter (OA_TYPE BendyRuler) a été essayé : dans notre simulation, son fil
de calcul ne rend jamais de résultat et le drone reste à l'arrêt (docs/decisions/0005).
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class AvoidConfig:
    margin_m: float = 1.8           # écart gardé aux obstacles (rayon du drone compris)
    lookahead_m: float = 6.0        # longueur du segment vérifié devant le drone
    step_deg: float = 10.0
    max_dev_deg: float = 170.0
    speed_ms: float = 2.5
    slow_speed_ms: float = 1.2      # obstacle à moins de slow_dist_m
    slow_dist_m: float = 3.5


def _seg_dist(p, a, b) -> float:
    """Distance du point p au segment [a, b]."""
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def heading_clear(pos, heading: float, length: float, obstacles, margin: float) -> bool:
    pos = (pos[0], pos[1])
    end = (pos[0] + length * math.cos(heading), pos[1] + length * math.sin(heading))
    for o in obstacles:
        d0 = math.hypot(o[0] - pos[0], o[1] - pos[1])
        if d0 < margin:
            # déjà trop près : seules les directions qui s'en éloignent restent permises
            bearing = math.atan2(o[1] - pos[1], o[0] - pos[0])
            if math.cos(heading - bearing) > math.cos(math.radians(75)):
                return False
            continue
        if _seg_dist(o, pos, end) < margin:
            return False
    return True


def choose_heading(pos, goal, obstacles, cfg: AvoidConfig | None = None, prev_offset_deg: float = 0.0):
    """Renvoie (cap ENU en radians, écart en degrés par rapport à la destination), ou
    (None, None) si toutes les directions sont bouchées."""
    cfg = cfg or AvoidConfig()
    dx, dy = goal[0] - pos[0], goal[1] - pos[1]
    base = math.atan2(dy, dx)
    length = min(cfg.lookahead_m, math.hypot(dx, dy))
    first = 1.0 if prev_offset_deg >= 0 else -1.0
    offsets = [0.0]
    k = 1
    while k * cfg.step_deg <= cfg.max_dev_deg:
        offsets += [first * k * cfg.step_deg, -first * k * cfg.step_deg]
        k += 1
    for off in offsets:
        h = base + math.radians(off)
        if heading_clear(pos, h, max(length, 0.5), obstacles, cfg.margin_m):
            return h, off
    return None, None


def velocity_command(pos, goal, obstacles, cfg: AvoidConfig | None = None, prev_offset_deg: float = 0.0):
    """Vitesse horizontale (vx, vy) en m/s, cap à tenir (nez vers la direction de vol) et écart
    choisi. Vitesse nulle si tout est bouché."""
    cfg = cfg or AvoidConfig()
    h, off = choose_heading(pos, goal, obstacles, cfg, prev_offset_deg)
    if h is None:
        return (0.0, 0.0), None, prev_offset_deg
    nearest = min((math.hypot(o[0] - pos[0], o[1] - pos[1]) for o in obstacles), default=math.inf)
    v = cfg.slow_speed_ms if nearest < cfg.slow_dist_m else cfg.speed_ms
    v = min(v, math.hypot(goal[0] - pos[0], goal[1] - pos[1]))   # pas de dépassement de la cible
    return (v * math.cos(h), v * math.sin(h)), h, off
