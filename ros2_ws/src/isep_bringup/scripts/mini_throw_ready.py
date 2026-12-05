#!/usr/bin/env python3
"""Prépare le petit drone (isep_mini) au largage : mode THROW puis armement, moteurs arrêtés.

À lancer une fois le SITL ArduCopter du petit drone démarré, AVANT le décollage d'isep_vtol :
    python3 ros2_ws/src/isep_bringup/scripts/mini_throw_ready.py      # SITL -I1, tcp:127.0.0.1:5770
    python3 ros2_ws/src/isep_bringup/scripts/mini_throw_ready.py --master udp:127.0.0.1:14560

Le petit drone attend ensuite la chute libre (ouverture de la soute) pour démarrer ses moteurs.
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


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--master", default="tcp:127.0.0.1:5770")
    ap.add_argument("--timeout", type=float, default=180.0, help="secondes pour obtenir GPS + EKF et armer")
    args = ap.parse_args(argv)

    m = mavutil.mavlink_connection(args.master, source_system=254)
    hb = m.wait_heartbeat(timeout=30)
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

    last = 0.0
    while time.time() < deadline:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        if hb is None or hb.get_srcSystem() != m.target_system:
            continue
        armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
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
