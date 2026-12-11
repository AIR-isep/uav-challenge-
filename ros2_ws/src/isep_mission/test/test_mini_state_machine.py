import math

from isep_mission.mini_state_machine import MiniConfig, MiniInputs, MiniMissionStateMachine, MiniState

VTOL = (100.0, -50.0, 40.0)
PERSON = (55.0, -105.0)


def gotos(actions):
    return [a for a in actions if a[0] == "goto"]


def vels(actions):
    return [a for a in actions if a[0] == "velocity"]


def fly(sm, now, pos, **kw):
    base = dict(now=now, released=True, connected=True, armed=True, mode="GUIDED", pos=pos, vtol_pos=VTOL)
    base.update(kw)
    return sm.step(MiniInputs(**base))


def to_transit(sm):
    sm.step(MiniInputs(now=0, connected=True, armed=True, mode="THROW"))
    assert sm.state == MiniState.WAIT_RELEASE
    sm.step(MiniInputs(now=1, released=True, connected=True, armed=True, mode="THROW"))
    assert sm.state == MiniState.STABILIZE
    # chute : vitesse verticale forte, on attend
    sm.step(MiniInputs(now=2, released=True, connected=True, armed=True, mode="THROW",
                       pos=(100, -50, 37), vz=-4.0))
    assert sm.state == MiniState.STABILIZE
    sm.step(MiniInputs(now=5, released=True, connected=True, armed=True, mode="THROW",
                       pos=(100, -50, 36), vz=0.1))
    assert sm.state == MiniState.GUIDED
    a = sm.step(MiniInputs(now=5.1, released=True, connected=True, armed=True, mode="THROW", pos=(100, -50, 36)))
    assert ("set_mode", "GUIDED") in a
    a = fly(sm, 6, (100, -50, 36))
    assert sm.state == MiniState.DESCEND
    assert gotos(a)[0][1] == (100, -50, 2.0)
    a = fly(sm, 20, (100, -50, 2.2))
    assert sm.state == MiniState.TRANSIT
    # route dégagée : vitesse vers la personne (sud-ouest), nez dans la direction de vol
    (vx, vy, vz), yaw = vels(a)[0][1], vels(a)[0][2]
    assert vx < 0 and vy < 0 and vz < 0
    assert abs(yaw - math.atan2(-55.0, -45.0)) < 1e-6


def test_nominal_find_and_join():
    sm = MiniMissionStateMachine(MiniConfig(person_xy=PERSON))
    to_transit(sm)
    # une consigne de vitesse à chaque tick, aucune consigne de position
    a = fly(sm, 21, (90, -60, 2.0))
    assert len(vels(a)) == 1 and not gotos(a)
    # 4 images sur 5 : pas encore confirmé ; une image ratée remet à zéro
    for k in range(4):
        fly(sm, 22 + k * 0.1, (70, -85, 2.0), person_seen=True)
    fly(sm, 22.5, (70, -85, 2.0), person_seen=False)
    assert sm.state == MiniState.TRANSIT
    for k in range(5):
        a = fly(sm, 23 + k * 0.1, (70, -85, 2.0), person_seen=True)
    assert sm.state == MiniState.CLIMB and sm.person_found
    assert ("person_found", (70, -85)) in a
    assert gotos(a)[0][1] == (70, -85, 38.0)           # montée à la verticale
    a = fly(sm, 40, (70, -85, 37.8))
    assert sm.state == MiniState.JOIN
    assert gotos(a)[0][1] == (100.0, -50.0, 38.0)      # 2 m sous isep_vtol
    fly(sm, 60, (100.2, -50.1, 38.1))
    fly(sm, 62, (100.1, -50.0, 38.0))
    assert sm.state == MiniState.JOIN
    fly(sm, 63.5, (100.0, -50.0, 38.0))
    assert sm.state == MiniState.HOLD
    # isep_vtol se déplace : le petit drone suit
    a = fly(sm, 70, (100.0, -50.0, 38.0), vtol_pos=(110.0, -50.0, 40.0))
    assert gotos(a)[0][1] == (110.0, -50.0, 38.0)


def test_search_then_climb_without_person():
    sm = MiniMissionStateMachine(MiniConfig(person_xy=PERSON))
    to_transit(sm)
    fly(sm, 40, (57, -101, 2.0))
    assert sm.state == MiniState.SEARCH
    yaws = []
    t = 41
    while sm.state == MiniState.SEARCH and t < 100:
        yaws += [g[2] for g in gotos(fly(sm, t, (57, -101, 2.0))) if g[2] is not None]
        t += 2.5
    assert sm.state == MiniState.CLIMB and sm.person_found is False
    assert len(yaws) == 12 and yaws[1] == math.radians(30)


def test_search_finds_person():
    sm = MiniMissionStateMachine(MiniConfig(person_xy=PERSON))
    to_transit(sm)
    fly(sm, 40, (57, -101, 2.0))
    for k in range(5):
        fly(sm, 41 + k * 0.1, (57, -101, 2.0), person_seen=True)
    assert sm.state == MiniState.CLIMB and sm.person_found


def test_pilot_takeover_stops_orders():
    sm = MiniMissionStateMachine(MiniConfig(person_xy=PERSON))
    to_transit(sm)
    a = fly(sm, 30, (80, -70, 2.0), mode="LOITER")
    assert sm.state == MiniState.MANUAL
    assert not gotos(fly(sm, 31, (80, -70, 2.0), mode="GUIDED"))


def test_no_recovery_after_release():
    sm = MiniMissionStateMachine()
    sm.step(MiniInputs(now=0, released=True))
    sm.step(MiniInputs(now=20, released=True, connected=True, armed=False, pos=(0, 0, 0)))
    assert sm.state == MiniState.MANUAL


def test_stop_following_landing_vtol():
    sm = MiniMissionStateMachine(MiniConfig(person_xy=PERSON))
    to_transit(sm)
    for k in range(5):
        fly(sm, 23 + k * 0.1, (70, -85, 2.0), person_seen=True)
    fly(sm, 40, (70, -85, 38.0))
    for t in (50, 52, 54):
        fly(sm, t, (100, -50, 38.0))
    assert sm.state == MiniState.HOLD
    a = fly(sm, 60, (100.4, -50.3, 38.0), vtol_pos=(100, -50, 8.0))
    assert gotos(a)[0][1] == (100.4, -50.3, 38.0)      # reste sur place, ne descend pas avec lui
    assert not gotos(fly(sm, 61, (100.4, -50.3, 38.0), vtol_pos=(100, -50, 5.0)))


def test_transit_goes_around_tree():
    sm = MiniMissionStateMachine(MiniConfig(person_xy=PERSON))
    to_transit(sm)
    # tronc d'arbre à 3 m droit devant, sur la route de la personne
    pos = (80.0, -75.0, 2.0)
    h = math.atan2(PERSON[1] - pos[1], PERSON[0] - pos[0])
    tree = [(pos[0] + 3 * math.cos(h) + 0.2 * k, pos[1] + 3 * math.sin(h)) for k in (-1, 0, 1)]
    a = fly(sm, 21, pos, obstacles=tree)
    assert any(x[0] == "log" and "contournement" in x[1] for x in a)
    yaw = vels(a)[0][2]
    assert abs(math.remainder(yaw - h, math.tau)) > math.radians(20)


def test_transit_blocked_stops():
    sm = MiniMissionStateMachine(MiniConfig(person_xy=PERSON))
    to_transit(sm)
    pos = (80.0, -75.0, 2.0)
    ring = [(pos[0] + 1.0 * math.cos(math.radians(d)), pos[1] + 1.0 * math.sin(math.radians(d)))
            for d in range(0, 360, 10)]
    a = fly(sm, 21, pos, obstacles=ring)
    (vx, vy, _), _ = vels(a)[0][1], vels(a)[0][2]
    assert vx == 0 and vy == 0
    assert any(x[0] == "log" and "bouchées" in x[1] for x in a)
