"""Machine à états du petit drone après le largage, sans dépendance ROS (testable avec pytest).

Le nœud ROS (mini_mission_node.py) remplit un objet MiniInputs à chaque tick, appelle
MiniMissionStateMachine.step() et exécute les actions renvoyées (MAVROS du petit drone).
Positions en mètres dans un repère local commun aux deux drones : x vers l'est, y vers le
nord, z hauteur au-dessus du point de départ (les deux drones partent du même point).

Déroulé nominal :
  WAIT_RELEASE --(soute ouverte)--> STABILIZE --(THROW a repris : armé, vitesse verticale faible)-->
  GUIDED --(mode GUIDED)--> DESCEND --(hauteur de croisière, sous les houppiers)-->
  TRANSIT --(personne vue N images de suite)--> CLIMB --(hauteur du rendez-vous)-->
  JOIN --(sous isep_vtol, à join_below_m en dessous, stable)--> HOLD
TRANSIT --(arrivé dans la zone sans l'avoir vue)--> SEARCH : tour sur place par pas de lacet ;
  personne vue -> CLIMB ; tour complet sans la voir -> CLIMB quand même (person_found = False).
En TRANSIT, le petit drone est piloté en vitesse, nez dans la direction de vol (la caméra
regarde où il va) : avoidance.velocity_command choisit à chaque tick une direction dégagée
d'après le LiDAR. Les autres phases (descente, montée, rendez-vous) se font au-dessus ou loin
des arbres, en consignes de position.
HOLD suit isep_vtol ; s'il descend sous follow_min_alt_m (atterrissage), le petit drone cesse
de le suivre et tient sa position : il ne doit pas se retrouver sous un drone qui se pose.
Hors de GUIDED après la prise de main (pilote, failsafe), la machine passe en MANUAL et
n'envoie plus rien.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum

from isep_mission.avoidance import AvoidConfig, velocity_command


class MiniState(str, Enum):
    WAIT_RELEASE = "WAIT_RELEASE"
    STABILIZE = "STABILIZE"
    GUIDED = "GUIDED"
    DESCEND = "DESCEND"
    TRANSIT = "TRANSIT"
    SEARCH = "SEARCH"
    CLIMB = "CLIMB"
    JOIN = "JOIN"
    HOLD = "HOLD"
    MANUAL = "MANUAL"


@dataclass
class MiniInputs:
    now: float                          # secondes
    released: bool = False              # verrou de soute d'isep_vtol ouvert (SERVO13)
    connected: bool = False             # MAVROS voit le petit drone
    armed: bool = False
    mode: str = ""
    pos: tuple[float, float, float] | None = None       # petit drone (x E, y N, z haut)
    vz: float = 0.0                     # vitesse verticale du petit drone (+ vers le haut)
    vtol_pos: tuple[float, float, float] | None = None  # isep_vtol
    person_seen: bool = False           # détection dans l'image de ce tick
    obstacles: list = field(default_factory=list)   # points (x, y) vus par le LiDAR


@dataclass
class MiniConfig:
    person_xy: tuple[float, float] = (0.0, 0.0)  # position approximative signalée de la personne
    cruise_alt_m: float = 2.0           # sous les houppiers (bas à 2,6 m en simulation), au niveau
                                        # du visage de la personne pour la caméra
    join_below_m: float = 2.0           # sous isep_vtol
    stabilize_min_s: float = 3.0        # après l'ouverture, laisser THROW reprendre la main
    stabilize_timeout_s: float = 15.0
    alt_tol_m: float = 0.7
    xy_tol_m: float = 1.0
    search_radius_m: float = 6.0        # arrivé dans la zone sans la voir : tour sur place
    search_step_deg: float = 30.0
    search_step_s: float = 2.5
    detect_frames: int = 5              # images consécutives pour confirmer la personne
    hold_stable_s: float = 3.0          # en place sous isep_vtol depuis ce temps : HOLD
    follow_min_alt_m: float = 10.0      # isep_vtol plus bas : on cesse de le suivre
    retarget_m: float = 1.0             # isep_vtol a bougé de plus : nouvelle consigne
    mode_retry_s: float = 2.0
    climb_rate_gain: float = 0.8        # vitesse verticale (m/s) par mètre d'écart, en TRANSIT
    avoid: AvoidConfig = field(default_factory=AvoidConfig)


def dist_xy(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


class MiniMissionStateMachine:
    """step() renvoie des actions : ("set_mode", "GUIDED"), ("goto", (x, y, z), yaw_enu_rad | None),
    ("velocity", (vx, vy, vz), yaw_enu_rad | None), ("person_found", (x, y)), ("log", texte)."""

    def __init__(self, config: MiniConfig | None = None):
        self.config = config or MiniConfig()
        self.state = MiniState.WAIT_RELEASE
        self.detail = "petit drone en soute"
        self.person_found: bool | None = None
        self._t_state = 0.0
        self._last_mode_req = -1e9
        self._seen_count = 0
        self._target: tuple[float, float, float] | None = None
        self._yaw: float | None = None
        self._search_steps = 0
        self._last_step = 0.0
        self._in_place_since: float | None = None
        self._climb_xy: tuple[float, float] = (0.0, 0.0)
        self._avoid_offset = 0.0
        self._blocked = False
        self._heading: float | None = None

    # --- outils ---
    def _go(self, state, now, detail, a):
        self.state = state
        self.detail = detail
        self._t_state = now
        a.append(("log", f"{state.value} : {detail}"))

    def _goto(self, target, a, yaw=None, force=False):
        """Nouvelle consigne seulement si elle change : renvoyer la même destination à
        ArduCopter relance sa trajectoire (et son évitement) à chaque fois."""
        c = self.config
        if (not force and self._target is not None and yaw == self._yaw
                and dist_xy(target, self._target) < c.retarget_m * 0.5
                and abs(target[2] - self._target[2]) < 0.3):
            return
        self._target, self._yaw = target, yaw
        a.append(("goto", target, yaw))

    # --- boucle ---
    def step(self, i: MiniInputs) -> list:
        a: list = []
        c = self.config
        s = self.state
        self._seen_count = self._seen_count + 1 if i.person_seen else 0
        seen = self._seen_count >= c.detect_frames

        # prise de main extérieure une fois en GUIDED
        if s in (MiniState.DESCEND, MiniState.TRANSIT, MiniState.SEARCH, MiniState.CLIMB,
                 MiniState.JOIN, MiniState.HOLD) and (i.mode != "GUIDED" or not i.armed):
            self._go(MiniState.MANUAL, i.now, f"mode {i.mode or '?'}, armé={i.armed} : plus aucun ordre", a)
            return a

        if s == MiniState.WAIT_RELEASE:
            if i.released:
                self._go(MiniState.STABILIZE, i.now, "soute ouverte, reprise en THROW", a)

        elif s == MiniState.STABILIZE:
            waited = i.now - self._t_state
            steady = i.connected and i.armed and i.pos is not None and abs(i.vz) < 0.5
            if waited >= c.stabilize_min_s and steady:
                self._go(MiniState.GUIDED, i.now, f"stabilisé à {i.pos[2]:.1f} m, passage en GUIDED", a)
            elif waited > c.stabilize_timeout_s:
                self._go(MiniState.MANUAL, i.now, "pas de reprise après le largage (armé ? THROW ?)", a)

        elif s == MiniState.GUIDED:
            if i.mode == "GUIDED":
                self._go(MiniState.DESCEND, i.now, f"descente à {c.cruise_alt_m:.0f} m", a)
                self._goto((i.pos[0], i.pos[1], c.cruise_alt_m), a, force=True)
            elif i.now - self._last_mode_req >= c.mode_retry_s:
                self._last_mode_req = i.now
                a.append(("set_mode", "GUIDED"))

        elif s == MiniState.DESCEND:
            if abs(i.pos[2] - c.cruise_alt_m) < c.alt_tol_m:
                self._go(MiniState.TRANSIT, i.now, "vers la zone de la personne, évitement actif", a)
                self._target = None
                self._transit(i, a)

        elif s == MiniState.TRANSIT:
            if seen:
                self._found(i, a, "personne vue en route")
            elif dist_xy(i.pos, c.person_xy) < c.search_radius_m:
                self._go(MiniState.SEARCH, i.now, "zone atteinte sans la voir : tour sur place", a)
                self._search_steps = 0
                self._last_step = -1e9
            else:
                self._transit(i, a)

        elif s == MiniState.SEARCH:
            if seen:
                self._found(i, a, "personne vue pendant le tour")
            elif i.now - self._last_step >= c.search_step_s:
                if self._search_steps * c.search_step_deg >= 360.0:
                    self.person_found = False
                    self._climb_xy = (i.pos[0], i.pos[1])
                    self._go(MiniState.CLIMB, i.now, "tour complet sans la voir : retour sous isep_vtol", a)
                    self._climb(i, a)
                else:
                    self._last_step = i.now
                    yaw = math.radians(self._search_steps * c.search_step_deg)
                    self._search_steps += 1
                    self._goto((i.pos[0], i.pos[1], c.cruise_alt_m), a, yaw=yaw)

        elif s == MiniState.CLIMB:
            if i.vtol_pos is not None and abs(i.pos[2] - self._join_alt(i)) < c.alt_tol_m:
                self._go(MiniState.JOIN, i.now, f"vers isep_vtol, {c.join_below_m:.0f} m en dessous", a)
                self._goto(self._join_target(i), a)
            else:
                self._climb(i, a)

        elif s in (MiniState.JOIN, MiniState.HOLD):
            if i.vtol_pos is None:
                return a
            if i.vtol_pos[2] < c.follow_min_alt_m:
                if self._target is None or self._target[:2] != (i.pos[0], i.pos[1]):
                    a.append(("log", "isep_vtol descend : le petit drone cesse de le suivre"))
                    self._goto((i.pos[0], i.pos[1], i.pos[2]), a, force=True)
                return a
            target = self._join_target(i)
            self._goto(target, a)
            in_place = (dist_xy(i.pos, target) < c.xy_tol_m and abs(i.pos[2] - target[2]) < c.alt_tol_m)
            if not in_place:
                self._in_place_since = None
            elif self._in_place_since is None:
                self._in_place_since = i.now
            elif s == MiniState.JOIN and i.now - self._in_place_since >= c.hold_stable_s:
                self._go(MiniState.HOLD, i.now, f"en place {c.join_below_m:.0f} m sous isep_vtol", a)
        return a

    def _transit(self, i, a):
        c = self.config
        (vx, vy), h, off = velocity_command(i.pos, c.person_xy, i.obstacles, c.avoid, self._avoid_offset)
        if h is None:
            if not self._blocked:
                a.append(("log", "toutes les directions bouchées : arrêt sur place"))
            self._blocked = True
        else:
            if self._blocked or (off != 0.0) != (self._avoid_offset != 0.0):
                a.append(("log", "route directe" if off == 0.0 else f"contournement : écart de {off:+.0f}°"))
            self._blocked = False
            self._avoid_offset = off
            self._heading = h
        vz = max(-1.0, min(1.0, c.climb_rate_gain * (c.cruise_alt_m - i.pos[2])))
        a.append(("velocity", (vx, vy, vz), self._heading))

    def _join_alt(self, i):
        return (i.vtol_pos[2] if i.vtol_pos else self.config.cruise_alt_m) - self.config.join_below_m

    def _join_target(self, i):
        return (i.vtol_pos[0], i.vtol_pos[1], self._join_alt(i))

    def _climb(self, i, a):
        # montée à la verticale d'abord : la personne est dans une clairière, les arbres autour
        self._goto((self._climb_xy[0], self._climb_xy[1], self._join_alt(i)), a)

    def _found(self, i, a, how):
        self.person_found = True
        self._climb_xy = (i.pos[0], i.pos[1])
        self._go(MiniState.CLIMB, i.now, f"{how} : montée puis retour sous isep_vtol", a)
        a.append(("person_found", (i.pos[0], i.pos[1])))
        self._climb(i, a)
