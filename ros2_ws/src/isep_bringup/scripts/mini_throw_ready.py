#!/usr/bin/env python3
"""Prépare le petit drone (isep_mini) au largage : mode THROW puis armement, moteurs arrêtés.

À lancer une fois le SITL ArduCopter du petit drone démarré, AVANT le décollage d'isep_vtol :
    python3 ros2_ws/src/isep_bringup/scripts/mini_throw_ready.py      # SITL -I1, tcp:127.0.0.1:5770
    python3 ros2_ws/src/isep_bringup/scripts/mini_throw_ready.py --master udp:127.0.0.1:14560

Le petit drone attend ensuite la chute libre (ouverture de la soute) pour démarrer ses moteurs.

Avec --no-arm (utilisé par sim.launch.py), le petit drone est seulement mis en THROW et reste
désarmé : isep_mission l'arme juste avant d'ouvrir la soute (paramètre mini_url). Armé dès le
sol, il détecte une fausse chute dans la soute quand isep_vtol freine en repassant en drone
(vitesse > 5 m/s en descente), démarre ses moteurs et reste plaqué dans le cône.
Nécessite pymavlink (installé avec MAVProxy).
"""
from __future__ import annotations

import argparse
import sys
import time

from pymavlink import mavutil

THROW = 18
EKF_READY = (mavutil.mavlink.EKF_ATTITUDE | mavutil.mavlink.EKF_POS_HORIZ_ABS
             | mavutil.mavlink.EKF_POS_VERT_ABS)


def lock_home(m) -> bool:
    """Fixe et verrouille le point de départ là où est le petit drone (au sol, dans la soute).

    Sinon ArduCopter le déplace à l'armement : armé en vol à 40 m, il se croirait à 0 m, sous
    THROW_ALT_MIN, et ne détecterait pas sa chute."""
    for _ in range(3):
        m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_DO_SET_HOME,
                                0, 1, 0, 0, 0, 0, 0, 0)
        ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
        while ack is not None and ack.command != mavutil.mavlink.MAV_CMD_DO_SET_HOME:
            ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
        if ack is not None and ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            return True
    return False


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--master", default="tcp:127.0.0.1:5770")
    ap.add_argument("--no-arm", action="store_true", help="mode THROW seulement, sans armer")
    ap.add_argument("--timeout", type=float, default=180.0, help="secondes pour obtenir GPS + EKF et armer")
    args = ap.parse_args(argv)

    m = mavutil.mavlink_connection(args.master, source_system=254)
    hb = None
    deadline_hb = time.time() + 30
    while time.time() < deadline_hb:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        if hb is not None and hb.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
            m.target_system, m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
            break
        hb = None
    if hb is None:
        print(f"aucun battement de cœur sur {args.master}", file=sys.stderr)
        return 1
    print(f"petit drone : système {m.target_system}")
    m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

    deadline = time.time() + args.timeout
    while time.time() < deadline:
        msg = m.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=2)
        if msg and (msg.flags & EKF_READY) == EKF_READY:
            break
    else:
        print("EKF non prêt (GPS ?)", file=sys.stderr)
        return 1

    if args.no_arm and not lock_home(m):
        print("échec : point de départ du petit drone non verrouillé", file=sys.stderr)
        return 1

    last = 0.0
    while time.time() < deadline:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        # seulement l'autopilote : MAVROS, branché sur le même drone, émet aussi des HEARTBEAT
        # avec le même numéro de système (composant 191, mode 0)
        if (hb is None or hb.get_srcSystem() != m.target_system
                or hb.get_srcComponent() != mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1):
            continue
        armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        if args.no_arm and hb.custom_mode == THROW:
            print("prêt : mode THROW, désarmé ; isep_mission l'armera avant d'ouvrir la soute")
            return 0
        if hb.custom_mode == THROW and armed:
            print("prêt : mode THROW, armé, moteurs arrêtés ; en attente de la chute")
            return 0
        if time.time() - last > 3:
            last = time.time()
            if hb.custom_mode != THROW:
                m.set_mode(THROW)
            elif not armed:
                m.arducopter_arm()
        st = m.recv_match(type="STATUSTEXT", blocking=False)
        if st:
            print(f"  {st.text}")
    print("échec : mode THROW ou armement refusé", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
