"""1112 hybrid_drive confirmed40 (safety_supervisor / controller / planner) against the simulated car.

Same nodes as the release's profile.launch.py (run_node.py per role: verified sources, native AEB
adapter, confirmed_policy, confirmed.yaml), without sllidar / vesc_driver / joy_node: in the
simulator sim_lidar, sim_vesc and sim_joystick publish /scan, /sensors/core and /joy.
The release folder is used as is (its run_node.py checks the source hashes on every start).
    ros2 launch sim_bridge/hybrid_confirmed_sim.launch.py      (use sim_bridge/run_controller.sh)
"""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable

RELEASE = Path(__file__).resolve().parents[1] / 'hybrid_drive_confirmed_20261112' / 'variants' / 'confirmed40'


def generate_launch_description():
    if not (RELEASE / 'run_node.py').is_file():
        raise RuntimeError(f'1112 driving release not found: {RELEASE}')
    actions = [SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
               SetEnvironmentVariable('OMP_NUM_THREADS', '1')]
    actions += [ExecuteProcess(cmd=[sys.executable, str(RELEASE / 'run_node.py'), role],
                               cwd=str(RELEASE), output='screen', name=f'hybrid_{role}')
                for role in ('supervisor', 'controller', 'planner')]
    return LaunchDescription(actions)
