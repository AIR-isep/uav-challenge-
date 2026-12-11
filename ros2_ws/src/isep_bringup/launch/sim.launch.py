"""Simulation complète : Gazebo (isep_vtol) + ArduPlane SITL + MAVROS + nœuds ISEP.

  ros2 launch isep_bringup sim.launch.py
  ros2 launch isep_bringup sim.launch.py gcs_ip:=192.168.1.42   # télémétrie vers le portable
  ros2 launch isep_bringup sim.launch.py gui:=false mission:=true
  ros2 launch isep_bringup sim.launch.py mini:=false               # sans SITL du petit drone

Liaisons :
  SITL SERIAL0 tcp:5760 -> MAVROS (qui relaie vers la station sol si gcs_ip est donné)
  SITL SERIAL1 tcp:5762 -> libre pour MAVProxy : mavproxy.py --master tcp:127.0.0.1:5762
Petit drone (isep_mini, ArduCopter -I1, JSON 9012) :
  SERIAL0 tcp:5770 -> mini_throw_ready.py (mode THROW, désarmé), puis isep_mission (armement au largage)
  SERIAL1 tcp:5772 -> libre pour MAVProxy
  SERIAL2 tcp:5773 -> MAVROS du petit drone (espace /mini) : mini_mission, LiDAR -> évitement
  largage : SERVO13 d'ArduPlane -> release_sim_bridge -> DetachableJoint d'isep_vtol
Après le largage (mini_mission) : descente sous la cime des arbres, route vers la personne
signalée (PERSON_REPORTED) avec évitement, confirmation par la caméra avant (person_detector),
puis retour 2 m sous isep_vtol.
"""
import os
import shutil
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MINI_URL = "tcp:127.0.0.1:5770"               # SERIAL0 du SITL du petit drone (-I1)
HOME = (-35.363262, 149.165237, 584.0, 0.0)   # identique au monde isep_runway
# Position signalée de la personne : ~5 m à côté de sa vraie place dans le monde (55 m E, 105 m S)
PERSON_REPORTED = (-35.364169, 149.165876)


def _truthy(v: str) -> bool:
    return v.lower() in ("1", "true", "yes", "on")


def setup(context):
    lc = {k: LaunchConfiguration(k).perform(context) for k in (
        "gui", "gcs_ip", "mission", "perception", "wipe", "ardupilot_home", "ardupilot_gazebo", "mission_file",
        "mini", "snapshot_dir", "auto_start")}
    bringup = Path(get_package_share_directory("isep_bringup"))
    desc = Path(get_package_share_directory("isep_description"))
    ap_home = Path(os.path.expanduser(lc["ardupilot_home"]))
    ap_gz = Path(os.path.expanduser(lc["ardupilot_gazebo"]))
    params = bringup / "ardupilot" / "params"
    perception = _truthy(lc["perception"])
    sim_time = {"use_sim_time": True}

    actions = [
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(ap_gz / "models")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(ap_gz / "worlds")),
        AppendEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", str(ap_gz / "build")),
    ]

    # --- Gazebo ---
    gz_args = f"-r -v3 {desc / 'worlds' / 'isep_runway.sdf'}"
    if not _truthy(lc["gui"]):
        gz_args = "-s " + gz_args
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items()))

    # --- ArduPlane SITL (modèle JSON = physique Gazebo) ---
    defaults = [ap_home / "Tools/autotest/default_params/quadplane.parm",
                params / "isep_vtol_gz.param",
                params / "generated" / "isep_vtol_servos.param",
                params / "common.param"]
    if perception:
        defaults.append(params / "rangefinder_mavlink.param")
    workdir = Path.home() / ".ros" / "isep_sitl"
    (workdir / "scripts").mkdir(parents=True, exist_ok=True)
    # mixage moteur (Q_FRAME_CLASS 15) : le SITL lit les scripts dans ./scripts
    shutil.copy(bringup / "ardupilot" / "scripts" / "generated" / "isep_vtol_motors.lua", workdir / "scripts")
    cmd = [str(ap_home / "build/sitl/bin/arduplane"), "--model", "JSON", "--speedup", "1", "--slave", "0",
           "--defaults", ",".join(str(d) for d in defaults), "--sim-address=127.0.0.1", "-I0",
           "--home", ",".join(str(v) for v in HOME)]
    if _truthy(lc["wipe"]):
        cmd.append("-w")
    actions.append(TimerAction(period=3.0, actions=[
        ExecuteProcess(cmd=cmd, cwd=str(workdir), output="screen", name="arduplane_sitl")]))

    # --- Petit drone : ArduCopter SITL instance 1, armé en mode THROW dans la soute ---
    if _truthy(lc["mini"]):
        mini_dir = Path.home() / ".ros" / "isep_sitl_mini"
        mini_dir.mkdir(parents=True, exist_ok=True)
        mini_cmd = [str(ap_home / "build/sitl/bin/arducopter"), "--model", "JSON", "--speedup", "1", "--slave", "0",
                    "--defaults", ",".join(str(d) for d in (ap_home / "Tools/autotest/default_params/copter.parm",
                                                            params / "isep_mini_gz.param")),
                    "--sim-address=127.0.0.1", "-I1", "--serial0", "tcp:0",
                    "--home", ",".join(str(v) for v in HOME)]
        if _truthy(lc["wipe"]):
            mini_cmd.append("-w")
        actions.append(TimerAction(period=3.0, actions=[
            ExecuteProcess(cmd=mini_cmd, cwd=str(mini_dir), output="screen", name="arducopter_mini_sitl")]))
        actions.append(TimerAction(period=8.0, actions=[
            ExecuteProcess(cmd=["python3", str(bringup / "scripts" / "mini_throw_ready.py"), "--no-arm"],
                           output="screen", name="mini_throw_ready")]))
        actions.append(Node(package="isep_mission", executable="release_sim_bridge",
                            parameters=[sim_time], output="screen"))
        # MAVROS du petit drone : SERIAL2 du SITL, espace de noms /mini (topics /mini/mavros/...)
        mavros_launch = Path(get_package_share_directory("mavros")) / "launch"
        actions.append(TimerAction(period=6.0, actions=[IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(mavros_launch / "node.launch")),
            launch_arguments={"fcu_url": "tcp://127.0.0.1:5773", "gcs_url": "", "namespace": "mini",
                              "tgt_system": "2", "tgt_component": "1",
                              "pluginlists_yaml": str(bringup / "config" / "mavros_mini_pluginlists.yaml"),
                              "config_yaml": str(mavros_launch / "apm_config.yaml")}.items())]))
        actions += [
            Node(package="isep_perception", executable="person_detector", output="screen",
                 parameters=[sim_time, {"snapshot_dir": os.path.expanduser(lc["snapshot_dir"])}]),
            Node(package="isep_perception", executable="proximity_bridge", parameters=[sim_time], output="screen"),
            Node(package="isep_mission", executable="mini_mission", output="screen",
                 parameters=[sim_time, {"home_lat": HOME[0], "home_lon": HOME[1],
                                        "person_lat": PERSON_REPORTED[0], "person_lon": PERSON_REPORTED[1]}]),
        ]

    # --- MAVROS ---
    gcs_url = f"udp://@{lc['gcs_ip']}:14550" if lc["gcs_ip"] else ""
    actions.append(TimerAction(period=5.0, actions=[IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(Path(get_package_share_directory("mavros")) / "launch" / "apm.launch")),
        launch_arguments={"fcu_url": "tcp://127.0.0.1:5760", "gcs_url": gcs_url,
                          "tgt_system": "1", "tgt_component": "1"}.items())]))

    # --- Pont Gazebo -> ROS 2 ---
    actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge",
                        parameters=[{"config_file": str(bringup / "config" / "gz_bridge.yaml")}],
                        output="screen"))

    if perception:
        actions += [
            Node(package="isep_perception", executable="rangefinder_bridge", parameters=[sim_time], output="screen"),
            Node(package="isep_perception", executable="target_detector", parameters=[sim_time], output="screen"),
        ]
    if _truthy(lc["mission"]) or _truthy(lc["auto_start"]):
        missions = bringup / "ardupilot" / "missions"
        mission_file = os.path.expanduser(lc["mission_file"]) or str(missions / "01_trajectoire_A.waypoints")
        if not os.path.isabs(mission_file) and not os.path.exists(mission_file):
            mission_file = str(missions / mission_file)      # nom seul : missions du dépôt
        actions.append(Node(package="isep_mission", executable="mission_node", output="screen",
                            parameters=[sim_time, {"mission_file": mission_file,
                                                         "mini_url": MINI_URL if _truthy(lc["mini"]) else "",
                                                         "mini_arm_script": str(bringup / "scripts" / "mini_throw_ready.py"),
                                                         "auto_start": _truthy(lc["auto_start"])}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="fenêtre Gazebo"),
        DeclareLaunchArgument("gcs_ip", default_value="", description="IP de la station sol (portable)"),
        DeclareLaunchArgument("mission", default_value="false", description="lancer isep_mission"),
        DeclareLaunchArgument("mission_file", default_value="",
                              description="fichier .waypoints (chemin, ou nom seul pour les missions du dépôt)"),
        DeclareLaunchArgument("auto_start", default_value="false",
                              description="lancer isep_mission et partir seul 10 s après la prise du GPS par l EKF (sans /isep/start)"),
        DeclareLaunchArgument("perception", default_value="true", description="détecteur + télémètre"),
        DeclareLaunchArgument("mini", default_value="true",
                              description="SITL du petit drone largué (isep_mini) + pont de largage"),
        DeclareLaunchArgument("snapshot_dir", default_value="",
                              description="dossier des images de détection de la personne (vide : aucune)"),
        DeclareLaunchArgument("wipe", default_value="true", description="repartir des fichiers .param"),
        DeclareLaunchArgument("ardupilot_home", default_value=os.environ.get("ARDUPILOT_HOME", "~/ardupilot")),
        DeclareLaunchArgument("ardupilot_gazebo", default_value=os.environ.get("ARDUPILOT_GAZEBO", "~/ardupilot_gazebo")),
        OpaqueFunction(function=setup),
    ])
