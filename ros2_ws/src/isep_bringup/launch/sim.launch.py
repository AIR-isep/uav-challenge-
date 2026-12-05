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
  largage : SERVO13 d'ArduPlane -> release_sim_bridge -> DetachableJoint d'isep_vtol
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


def _truthy(v: str) -> bool:
    return v.lower() in ("1", "true", "yes", "on")


def setup(context):
    lc = {k: LaunchConfiguration(k).perform(context) for k in (
        "gui", "gcs_ip", "mission", "perception", "wipe", "ardupilot_home", "ardupilot_gazebo", "mission_file",
        "mini")}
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
    if _truthy(lc["mission"]):
        mission_file = lc["mission_file"] or str(bringup / "ardupilot" / "missions" / "01_trajectoire_A.waypoints")
        actions.append(Node(package="isep_mission", executable="mission_node", output="screen",
                            parameters=[sim_time, {"mission_file": mission_file,
                                                         "mini_url": MINI_URL if _truthy(lc["mini"]) else "",
                                                         "mini_arm_script": str(bringup / "scripts" / "mini_throw_ready.py")}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="fenêtre Gazebo"),
        DeclareLaunchArgument("gcs_ip", default_value="", description="IP de la station sol (portable)"),
        DeclareLaunchArgument("mission", default_value="false", description="lancer isep_mission"),
        DeclareLaunchArgument("mission_file", default_value="", description="fichier .waypoints"),
        DeclareLaunchArgument("perception", default_value="true", description="détecteur + télémètre"),
        DeclareLaunchArgument("mini", default_value="true",
                              description="SITL du petit drone largué (isep_mini) + pont de largage"),
        DeclareLaunchArgument("wipe", default_value="true", description="repartir des fichiers .param"),
        DeclareLaunchArgument("ardupilot_home", default_value=os.environ.get("ARDUPILOT_HOME", "~/ardupilot")),
        DeclareLaunchArgument("ardupilot_gazebo", default_value=os.environ.get("ARDUPILOT_GAZEBO", "~/ardupilot_gazebo")),
        OpaqueFunction(function=setup),
    ])
