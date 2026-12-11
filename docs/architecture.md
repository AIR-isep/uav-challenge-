# Architecture

```mermaid
flowchart LR
  subgraph monde[Gazebo ou monde réel]
    GZ[Physique et capteurs]
  end
  AP[ArduPilot<br/>SITL ou carte de vol]
  subgraph ros[ROS 2 Jazzy, Raspberry Pi 5 en vol]
    PER[isep_perception]
    MIS[isep_mission]
    MAV[MAVROS]
  end
  GCS[Station sol<br/>Mission Planner / MAVProxy]
  GZ <-->|JSON UDP 9002| AP
  GZ -->|ros_gz_bridge| PER
  PER -->|/isep/target| MIS
  PER -->|distance_sensor| MAV
  MIS <-->|services MAVROS| MAV
  MAV <-->|MAVLink| AP
  MAV -.->|relais MAVLink UDP 14550| GCS
```

En vol, Gazebo est remplacé par les vrais capteurs et le SITL par la carte de vol : les nœuds ROS 2 restent
identiques, seul le fichier de lancement change (`sim.launch.py` ou `real.launch.py`).

## Topics et services

| Nom | Type | Producteur | Consommateur |
|---|---|---|---|
| `/isep_vtol/camera/image` | sensor_msgs/Image | Gazebo (pont) ou pilote caméra | target_detector |
| `/isep_vtol/lidar/scan` | sensor_msgs/LaserScan | Gazebo (pont) ou RPLidar | (cartographie, à venir) |
| `/isep_vtol/rangefinder` | sensor_msgs/LaserScan | Gazebo (pont) | rangefinder_bridge |
| `/mavros/rangefinder_sub` | sensor_msgs/Range | rangefinder_bridge ou pilote radar | MAVROS -> ArduPilot |
| `/isep/target` | isep_interfaces/Target | target_detector | mission_node |
| `/isep/mission_state` | isep_interfaces/MissionState | mission_node | station sol, rosbag |
| `/isep/start` | std_srvs/Trigger | opérateur | mission_node |
| `/mavros/rc/out` | mavros_msgs/RCOut | MAVROS | release_sim_bridge (simulation) |
| `/isep_vtol/release/detach` | std_msgs/Empty | release_sim_bridge | Gazebo (pont) : largage du petit drone |
| `/mavros/state`, `/mavros/extended_state` | mavros_msgs | MAVROS | mission_node |
| `/isep_mini/camera/image` | sensor_msgs/Image | Gazebo (pont) | person_detector |
| `/isep_mini/lidar/scan` | sensor_msgs/LaserScan | Gazebo (pont) | proximity_bridge, mini_mission |
| `/isep_mini/person` | isep_interfaces/Target | person_detector | mini_mission |
| `/mini/mavros/obstacle/send` | sensor_msgs/LaserScan | proximity_bridge | MAVROS du petit drone -> ArduCopter (filet de sécurité) |
| `/mini/mavros/setpoint_raw/local`, `.../global` | mavros_msgs | mini_mission | MAVROS du petit drone : vitesses (TRANSIT), positions |
| `/isep_mini/mission_state` | isep_interfaces/MissionState | mini_mission | station sol, rosbag |

## Sorties de la carte de vol

| SERVO | Fonction | Rôle |
|---|---|---|
| 1, 2 | 4 Aileron | ailerons gauche, droit |
| 3, 4 | 79, 80 | empennage en V gauche, droit |
| 5 | 33 Motor1 | moteur avant droit (CCW) |
| 6 | 34 Motor2 | moteur avant gauche (CW) |
| 8 | 35 Motor3 | moteur arrière (CCW) |
| 9, 10 | 75, 76 | basculement nacelle avant gauche, droite |
| 11 | 45 | basculement moteur arrière |
| 12 | (à définir) | largage de la charge, commandé par la mission (`DO_SET_SERVO`) |
| 13 | 0 | verrou de soute du petit drone : 1100 fermé, 1900 ouvert (`DO_SET_SERVO`) |

Cette table est générée depuis `isep_vtol.yaml` : la source de vérité est
`ardupilot/params/generated/isep_vtol_servos.param`.

## Décisions
- [0001 : ROS 2 Jazzy et MAVROS](decisions/0001-jazzy-mavros.md)
- [0002 : configuration tilt-tri à lacet vectoriel](decisions/0002-tilt-tri.md)
- [0003 : modèle généré depuis un fichier YAML](decisions/0003-modele-genere.md)
- [0004 : largage du petit drone en stationnaire](decisions/0004-largage-petit-drone.md)
- [0005 : recherche d'une personne par le petit drone](decisions/0005-recherche-petit-drone.md)
