"""Machine à états de mission, sans dépendance ROS (testable avec pytest seul).

Le nœud ROS (mission_node.py) remplit un objet Inputs à chaque tick, appelle
MissionStateMachine.step() et exécute les actions renvoyées (services MAVROS).

Déroulé nominal :
  IDLE --(ordre de départ)--> UPLOAD_MISSION --(mission acceptée)--> ARMING
  ARMING --(mode AUTO + armé)--> MISSION --(posé + désarmé)--> DONE
  MISSION --(cible vue)--> TARGET_FOUND --(largage demandé)--> MISSION
En MISSION ou TARGET_FOUND, le petit drone (soute ventrale) est largué une seule fois,
quand le drone repasse en stationnaire après un vol en avion : état VTOL « MC », assez
haut, vitesses horizontale et verticale faibles pendant release_stable_s.
Toute reprise de main par un failsafe d'ArduPilot (RTL, QRTL, QLAND...) pendant
la mission fait passer en FAILSAFE : le nœud n'envoie alors plus aucun ordre.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class State(str, Enum):
    IDLE = "IDLE"
    UPLOAD_MISSION = "UPLOAD_MISSION"
    ARMING = "ARMING"
    MISSION = "MISSION"
    TARGET_FOUND = "TARGET_FOUND"
    FAILSAFE = "FAILSAFE"
    DONE = "DONE"
    ABORTED = "ABORTED"


# Modes ArduPlane qui signalent qu'un failsafe a pris la main
FAILSAFE_MODES = frozenset({"RTL", "QRTL", "QLAND", "LOITER_TO_QLAND"})

# MAV_VTOL_STATE (ExtendedState.vtol_state)
VTOL_STATE_MC = 3   # multirotor : stationnaire
VTOL_STATE_FW = 4   # avion


@dataclass
class Inputs:
    now: float                      # secondes (horloge ROS)
    connected: bool = False         # MAVROS voit l'autopilote
    armed: bool = False
    mode: str = ""
    landed: bool = True             # ExtendedState.landed_state == ON_GROUND
    start_requested: bool = False   # service /isep/start appelé
    mission_upload_ok: bool | None = None   # résultat du dernier envoi, None si en cours
    target_detected: bool = False
    target_confidence: float = 0.0
    vtol_state: int = 0             # ExtendedState.vtol_state (VTOL_STATE_MC, VTOL_STATE_FW...)
    rel_alt_m: float = 0.0          # hauteur au-dessus du point de départ
    speed_h_ms: float = 0.0         # vitesse sol horizontale
    speed_v_ms: float = 0.0         # vitesse verticale (+ vers le haut)


@dataclass
class Config:
    arming_retry_s: float = 2.0
    arming_max_attempts: int = 10
    upload_timeout_s: float = 15.0
    target_min_confidence: float = 0.6
    drop_enabled: bool = True
    # largage du petit drone en stationnaire
    release_enabled: bool = True
    release_min_alt_m: float = 10.0
    release_max_speed_h_ms: float = 1.0
    release_max_speed_v_ms: float = 0.5
    release_stable_s: float = 3.0


@dataclass
class MissionStateMachine:
    config: Config = field(default_factory=Config)
    state: State = State.IDLE
    detail: str = "en attente de l'ordre de départ"
    _entered_at: float = 0.0
    _last_attempt: float = -1e9
    _attempts: int = 0
    _dropped: bool = False
    _was_airborne: bool = False
    released: bool = False          # petit drone largué
    _seen_fixed_wing: bool = False
    _hover_since: float | None = None

    # ------------------------------------------------------------------
    def _go(self, state: State, now: float, detail: str, actions: list):
        self.state, self.detail, self._entered_at = state, detail, now
        self._attempts, self._last_attempt = 0, -1e9
        actions.append(("log", f"{state.value} : {detail}"))

    def step(self, i: Inputs) -> list[tuple]:
        """Fait avancer la machine d'un pas. Renvoie la liste des actions à exécuter :
        ("upload_mission",), ("set_mode", "AUTO"), ("arm", True), ("drop",), ("release_mini",),
        ("log", texte)."""
        a: list[tuple] = []
        s = self.state

        if not i.connected and s not in (State.IDLE, State.DONE, State.ABORTED, State.FAILSAFE):
            if not i.armed and s in (State.UPLOAD_MISSION, State.ARMING):
                self._go(State.ABORTED, i.now, "liaison autopilote perdue avant le décollage", a)
            return a

        if s == State.IDLE:
            if i.start_requested:
                if not i.connected:
                    a.append(("log", "départ refusé : autopilote non connecté"))
                else:
                    self._go(State.UPLOAD_MISSION, i.now, "envoi de la mission", a)
                    a.append(("upload_mission",))

        elif s == State.UPLOAD_MISSION:
            if i.mission_upload_ok is True:
                self._go(State.ARMING, i.now, "mission acceptée, passage en AUTO et armement", a)
            elif i.mission_upload_ok is False:
                self._go(State.ABORTED, i.now, "mission refusée par l'autopilote", a)
            elif i.now - self._entered_at > self.config.upload_timeout_s:
                self._go(State.ABORTED, i.now, "pas de réponse à l'envoi de mission", a)

        elif s == State.ARMING:
            if i.armed and i.mode == "AUTO":
                self._was_airborne = False
                self._go(State.MISSION, i.now, "mission en cours", a)
            elif i.now - self._last_attempt >= self.config.arming_retry_s:
                if self._attempts >= self.config.arming_max_attempts:
                    self._go(State.ABORTED, i.now, "armement impossible (vérifier les pré-armements)", a)
                else:
                    self._attempts += 1
                    self._last_attempt = i.now
                    if i.mode != "AUTO":
                        a.append(("set_mode", "AUTO"))
                    if not i.armed:
                        a.append(("arm", True))

        elif s in (State.MISSION, State.TARGET_FOUND):
            if not i.landed:
                self._was_airborne = True
            if i.mode in FAILSAFE_MODES:
                self._go(State.FAILSAFE, i.now, f"l'autopilote a pris la main ({i.mode})", a)
            elif self._was_airborne and i.landed and not i.armed:
                self._go(State.DONE, i.now, "posé et désarmé", a)
            elif s == State.MISSION and i.target_detected and i.target_confidence >= self.config.target_min_confidence:
                self._go(State.TARGET_FOUND, i.now, f"cible vue (confiance {i.target_confidence:.2f})", a)
                if self.config.drop_enabled and not self._dropped:
                    self._dropped = True
                    a.append(("drop",))
            elif s == State.TARGET_FOUND and not i.target_detected:
                self._go(State.MISSION, i.now, "cible hors champ, mission poursuivie", a)
            if self.state in (State.MISSION, State.TARGET_FOUND):
                self._check_release(i, a)

        elif s == State.FAILSAFE:
            if i.landed and not i.armed:
                self._go(State.DONE, i.now, "posé après failsafe", a)

        return a

    def _check_release(self, i: Inputs, a: list):
        """Largage du petit drone : stationnaire stable, après un passage en avion."""
        c = self.config
        if not c.release_enabled or self.released:
            return
        if i.vtol_state == VTOL_STATE_FW and not i.landed:
            self._seen_fixed_wing = True
        hovering = (self._seen_fixed_wing and not i.landed and i.vtol_state == VTOL_STATE_MC
                    and i.rel_alt_m >= c.release_min_alt_m
                    and i.speed_h_ms <= c.release_max_speed_h_ms
                    and abs(i.speed_v_ms) <= c.release_max_speed_v_ms)
        if not hovering:
            self._hover_since = None
            return
        if self._hover_since is None:
            self._hover_since = i.now
        if i.now - self._hover_since >= c.release_stable_s:
            self.released = True
            self.detail = f"petit drone largué en stationnaire à {i.rel_alt_m:.0f} m"
            a.append(("release_mini",))
            a.append(("log", self.detail))
