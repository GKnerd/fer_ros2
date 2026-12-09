"""
The handover demo with the robot dynamics of the simulation campaign (NON-DEFAULT).

handover_demo.launch.py, every argument forwarded, with the MuJoCo joint damping and friction loss
overridden through FER_SIM_DAMPING / FER_SIM_FRICTION (fer_ros2_bringup
urdf/mujoco/fer_mujoco_inputs.xacro): damping off and a friction set identified for the FER
(Panda) from measurements, the setting of every campaign run. handover_demo.launch.py alone keeps
the dynamics.yaml values. The launch arguments win over FER_SIM_* set in the shell. The override
is logged as a NON-DEFAULT warning at start. MuJoCo only: hardware:=real ignores it.

    ros2 launch fer_handover handover_demo_sim_dynamics.launch.py bringup:=light \
        scenario:=C9_side_then_curve variant:=v2

sim_damping (N·m·s/rad) and sim_friction (N·m): one value for all joints or 7 comma-separated.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch.logging
from launch.substitutions import LaunchConfiguration

DAMPING = '0'
FRICTION = '0.27,0.44,0.32,0.64,0.42,0.15,0.28'


def _demo() -> str:
    return os.path.join(get_package_share_directory('fer_handover'), 'launch',
                        'handover_demo.launch.py')


def _checked(name: str, value: str) -> str:
    """Return value if it is one number or 7 comma-separated numbers, else raise."""
    items = value.split(',')
    try:
        [float(v) for v in items]
    except ValueError:
        raise RuntimeError(f'{name}: not a number list: {value!r}')
    if len(items) not in (1, 7):
        raise RuntimeError(f'{name}: 1 or 7 values expected, got {len(items)}: {value!r}')
    return value


def _dynamics(context):
    damping = _checked('sim_damping', context.launch_configurations['sim_damping'])
    friction = _checked('sim_friction', context.launch_configurations['sim_friction'])
    launch.logging.get_logger('handover_demo_sim_dynamics').warning(
        f'NON-DEFAULT (sim dynamics): MuJoCo joint damping {damping}, friction loss {friction} '
        '(FER_SIM_DAMPING / FER_SIM_FRICTION; handover_demo.launch.py uses dynamics.yaml)')
    return [SetEnvironmentVariable('FER_SIM_DAMPING', damping),
            SetEnvironmentVariable('FER_SIM_FRICTION', friction)]


def generate_launch_description() -> LaunchDescription:
    source = PythonLaunchDescriptionSource(_demo())
    demo_args = source.try_get_launch_description_without_context().get_launch_arguments()
    declared = [DeclareLaunchArgument(a.name, default_value=a.default_value,
                                      description=a.description) for a in demo_args]
    declared += [
        DeclareLaunchArgument('sim_damping', default_value=DAMPING,
                              description='MuJoCo joint damping, N·m·s/rad: one value or 7 '
                                          'comma-separated (campaign: 0).'),
        DeclareLaunchArgument('sim_friction', default_value=FRICTION,
                              description='MuJoCo joint friction loss, N·m: one value or 7 '
                                          'comma-separated (campaign set by default).'),
    ]
    forwarded = {a.name: LaunchConfiguration(a.name) for a in demo_args}
    return LaunchDescription(declared + [
        OpaqueFunction(function=_dynamics),
        IncludeLaunchDescription(source, launch_arguments=forwarded.items()),
    ])
