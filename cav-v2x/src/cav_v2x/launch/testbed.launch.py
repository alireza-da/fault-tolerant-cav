"""V2X testbed: OBU emulator -> attack injector -> channel emulator -> ego app, optionally recording a bag.

    ros2 launch cav_v2x testbed.launch.py                       # honest baseline
    ros2 launch cav_v2x testbed.launch.py record:=true
    ros2 launch cav_v2x testbed.launch.py attack:=const_pos_offset attacker_fraction:=0.3 record:=true
    ros2 launch cav_v2x testbed.launch.py config:=/ws/my_experiment.yaml
    ros2 launch cav_v2x testbed.launch.py ego_app:=false        # V2X layer only
    ros2 launch cav_v2x testbed.launch.py cavs:=5 silent_fraction:=0.3   # mixed traffic

cavs: number of self driving traffic cars besides the ego, one cav_app process each. Keep it equal
to _cavCount of CavFleet in the scene (tools/run_experiment.sh CAVS=5 sets both). With cavs > 0
every station is a receiver. silent_fraction: share of human driven cars without V2X.
attack_cavs:=true lets attacker_fraction pick self driving cars too, not only human driven ones.
sensor:=true gives the ego and the CAVs an on-board sensor, without which a silent car crossing
their path is invisible to them.

attack / attacker_fraction / attackers override the config file. Attack names:
cav_v2x.attacks.CATALOGUE. Bag directories are named after the attack.

AWSIM must be in Play: all nodes run on simulation time from /clock.
"""
import os
from datetime import datetime

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node

# Everything an experiment needs to be re-evaluated offline.
# Only the ego's inbox: with receivers ["*"] every station has one (about 30x the rx traffic).
RECORD_TOPICS = r"^/(clock|awsim/ground_truth/(actors|plans)|cav/.*|v2x/(?!rx/(?!ego/)).*|vehicle/status/velocity_status)$"


def _ego_settings(path):
    with open(path) as f:
        params = dict(yaml.safe_load(f)["ego_app"]["ros__parameters"])
    params.pop("route_lanelets", None)      # the ego's own route
    return params


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory("cav_v2x"), "config", "testbed.yaml")
    config = LaunchConfiguration("config")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    bag_dir = PythonExpression(["'", os.path.join(os.getcwd(), "bags", "testbed_"), stamp, "' + ('' if '",
                                LaunchConfiguration("attack"), "' in ('', 'none') else '_' + '",
                                LaunchConfiguration("attack"), "')"])

    common = {"use_sim_time": True}
    attack_overrides = {
        "attack": LaunchConfiguration("attack"),
        "attacker_fraction": ParameterValue(LaunchConfiguration("attacker_fraction"), value_type=float),
        "attack_cavs": ParameterValue(LaunchConfiguration("attack_cavs"), value_type=bool),
    }
    sensor = {"use_sensor": ParameterValue(LaunchConfiguration("sensor"), value_type=bool),
              # Waiting cars move up to the zone only in mixed traffic; off reproduces the older batches.
              "creep": ParameterValue(PythonExpression([LaunchConfiguration("cavs"), " > 0"]), value_type=bool)}
    traffic = {"silent_fraction": ParameterValue(LaunchConfiguration("silent_fraction"), value_type=float)}

    def network(context):
        """The nodes that depend on the number of CAVs."""
        cavs = int(LaunchConfiguration("cavs").perform(context))
        everyone = [{"receivers": ["*"]}] if cavs else []
        return [
            Node(package="cav_v2x", executable="attack_injector", name="attack_injector",
                 parameters=[config, common, attack_overrides, *everyone], output="screen"),
            Node(package="cav_v2x", executable="channel_emulator", name="channel_emulator",
                 parameters=[config, common, *everyone], output="screen"),
        ] + [
            # Same decision settings as the ego: the "ego_app" section of the config, by node name,
            # does not reach these nodes, so pass the shared values explicitly.
            Node(package="cav_v2x", executable="cav_app", name=f"cav_app{k}",
                 parameters=[_ego_settings(config.perform(context)), common, sensor,
                             {"slot": k, "decision_topic": f"/cav/slot{k}/decision"}], output="screen")
            for k in range(cavs)]

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("attack", default_value="none"),
        DeclareLaunchArgument("attacker_fraction", default_value="0.0"),
        DeclareLaunchArgument("ego_app", default_value="true"),
        DeclareLaunchArgument("cavs", default_value="0"),
        DeclareLaunchArgument("silent_fraction", default_value="0.0"),
        DeclareLaunchArgument("attack_cavs", default_value="false"),
        DeclareLaunchArgument("sensor", default_value="false"),
        Node(package="cav_v2x", executable="obu_emulator", name="obu_emulator",
             parameters=[config, common, {"tx_topic": "/v2x/obu"}, traffic], output="screen"),
        OpaqueFunction(function=network),
        Node(package="cav_v2x", executable="ego_app", name="ego_app",
             parameters=[config, common, sensor], output="screen",
             condition=IfCondition(LaunchConfiguration("ego_app"))),
        Node(package="cav_v2x", executable="sensor_emulator", name="sensor_emulator",
             parameters=[common], output="screen", condition=IfCondition(LaunchConfiguration("sensor"))),
        ExecuteProcess(
            cmd=["ros2", "bag", "record", "--use-sim-time", "-e", RECORD_TOPICS, "-o", bag_dir],
            condition=IfCondition(LaunchConfiguration("record")),
            output="screen"),
    ])
