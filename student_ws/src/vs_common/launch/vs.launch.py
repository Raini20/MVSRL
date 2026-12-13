"""Startet Simulation, Regler und Ablauf mit einem Befehl.

    ros2 launch vs_common vs.launch.py mode:=demo controller:=ibvs start:=3
    ros2 launch vs_common vs.launch.py mode:=demo controller:=both start:=4
    ros2 launch vs_common vs.launch.py mode:=eval gazebo_gui:=false
    ros2 launch vs_common vs.launch.py mode:=robustness gazebo_gui:=false

demo        ein Regler (oder mit both erst IBVS, dann PBVS) fährt von einer Startkonfiguration
            in die Sollpose, mit Kamerabildern. Bleibt offen, bis ein Fenster geschlossen wird
eval        beide Regler auf S1-S8 mit allen Verstärkungen, danach Kennzahlen und Diagramme
robustness  beide Regler mit Störungen im Kamerabild

Mit Gazebo-Fenster wird die Kamerabahn als Punktspur angezeigt (gz_trajectory). Das Fenster
wird mit eigener Ansicht gestartet (config/gazebo_gui.config), die Simulation der FH läuft
dafür ohne ihr eigenes Fenster.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# --- PARAMETER ---
MODES = ("demo", "eval", "robustness")
demo_output = "/root/vs_data/demo"   # Demo-Läufe getrennt von den Läufen der Evaluierung


def launch_setup(context):
    mode, controller, start, gain, delay = [
        LaunchConfiguration(name).perform(context)
        for name in ("mode", "controller", "start", "gain", "delay")]
    show_image = LaunchConfiguration("show_image").perform(context).lower() == "true"
    gazebo_gui = LaunchConfiguration("gazebo_gui").perform(context).lower() == "true"
    if mode not in MODES:
        raise ValueError(f"mode muss einer von {MODES} sein, nicht '{mode}'")

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare("vs_sim"), "/launch/vs_sim.launch.py"]),
        launch_arguments={"target": "feature", "image_view": "false",
                          "gazebo_gui": "false"}.items())

    controllers = [controller] if mode == "demo" and controller != "both" else ["ibvs", "pbvs"]
    remappings = [("/camera/image_raw", "/vs/image_test")] if mode == "robustness" else []
    actions = [simulation]
    windows = []   # schließt man eines in der Demo, endet alles
    actions += [Node(package=f"vs_{name}", executable="servo_node", output="screen",
                     remappings=remappings) for name in controllers]

    if gazebo_gui:
        gui_config = PathJoinSubstitution(
            [FindPackageShare("vs_common"), "config", "gazebo_gui.config"])
        windows.append(ExecuteProcess(cmd=["gz", "sim", "-g", "--gui-config", gui_config]))
        actions.append(Node(package="vs_common", executable="gz_trajectory", output="screen"))
    if mode == "robustness":
        actions.append(Node(package="vs_common", executable="disturb", output="screen"))
    if show_image and mode == "demo":
        topics = [f"/{name}/debug_image" for name in controllers]
        if len(topics) == 1:
            topics.insert(0, "/camera/image_raw")
        windows.append(Node(package="vs_common", executable="viewer", output="screen",
                            parameters=[{"topics": topics}]))

    actions += windows

    if mode == "demo":
        actions += [RegisterEventHandler(
            OnProcessExit(target_action=window, on_exit=[EmitEvent(event=Shutdown())]))
            for window in windows]
        task = Node(package="vs_common", executable="run_experiment", output="screen",
                    arguments=["--controller", controller, "--start", start, "--gain", gain,
                               "--output", demo_output])
    else:
        executable = "evaluate" if mode == "eval" else "robustness"
        task = Node(package="vs_common", executable=executable, output="screen")
        # Nach der Auswertung alles beenden
        actions.append(RegisterEventHandler(
            OnProcessExit(target_action=task, on_exit=[EmitEvent(event=Shutdown())])))

    # Warten, bis Simulation und Controller geladen sind
    actions.append(TimerAction(period=float(delay), actions=[task]))
    return actions


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("mode", default_value="demo",
                              description="demo, eval oder robustness"),
        DeclareLaunchArgument("controller", default_value="ibvs",
                              description="ibvs, pbvs oder both"),
        DeclareLaunchArgument("start", default_value="3",
                              description="Startkonfiguration der Demo, 1-8"),
        DeclareLaunchArgument("gain", default_value="2.0", description="Verstärkung λ der Demo"),
        DeclareLaunchArgument("gazebo_gui", default_value="true", description="Gazebo-Fenster"),
        DeclareLaunchArgument("show_image", default_value="true",
                              description="Kamerabilder anzeigen"),
        DeclareLaunchArgument("delay", default_value="20",
                              description="Wartezeit vor dem Ablauf [s]"),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=launch_setup)])
