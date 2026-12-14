from pathlib import Path
import shlex
import xml.etree.ElementTree as ET

from launch.substitutions import TextSubstitution
from simple_launch import SimpleLauncher, GazeboBridge


def generate_launch_description():
    # Copilot-assisted change: launch the installed world, spawn and bridges.
    sl = SimpleLauncher()
    sl.declare_arg('gui', default_value=True)
    sl.declare_arg('spawn', default_value=True)
    sl.declare_arg('ping360', default_value=False)
    sl.declare_arg('camera', default_value=True)
    sl.declare_arg('world', default_value=sl.find('bluerov2_description', 'demo_world.sdf'))
    sl.declare_arg('limit_to_demo_pool', default_value=True)

    def launch_setup():
        world_path = Path(sl.arg('world')).expanduser().resolve(strict=True)
        root = ET.parse(world_path).getroot()
        worlds = root.findall('world')
        if root.tag != 'sdf' or len(worlds) != 1 or not worlds[0].get('name'):
            raise ValueError(f'{world_path} must contain exactly one named SDF world')
        world_name = worlds[0].get('name')
        GazeboBridge.set_world_name(world_name)

        # A substitution prevents SimpleLauncher from attempting shell-based world discovery.
        world_file = TextSubstitution(text=shlex.quote(str(world_path)))
        with sl.group(if_arg='gui'):
            sl.gz_launch(world_file, '-r')

        with sl.group(unless_arg='gui'):
            sl.gz_launch(world_file, '-r -s')

        bridges = [GazeboBridge.clock(),
                   GazeboBridge('/ocean_current', '/current', 'geometry_msgs/Vector3',
                                GazeboBridge.ros2gz)]
        sl.create_gz_bridge(bridges)

        sl.node('bluerov_rl', 'state_location', parameters={
            'use_sim_time': True,
            'limit_to_demo_pool': sl.arg('limit_to_demo_pool'),
        })

        with sl.group(if_arg='spawn'):
            sl.include('bluerov2_description', 'upload_bluerov2_launch.py',
                       launch_arguments={'z': '-1.5', 'ping360': sl.arg('ping360'),
                                         'camera': sl.arg('camera'),
                                         'gazebo_world_name': world_name})

        return sl.launch_description()

    return sl.launch_description(launch_setup)()
