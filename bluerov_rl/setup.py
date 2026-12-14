from glob import glob

from setuptools import find_packages, setup

package_name = 'bluerov_rl'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    # Copilot-assisted change: install launch and visualization assets.
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='andrew',
    maintainer_email='andrew@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    # Copilot-assisted change: expose the RL and Ping360 nodes.
    entry_points={
        'console_scripts': [
            'rl_action_controller = bluerov_rl.rl_action_controller:main',
            'ping360_sweep = bluerov_rl.ping360_sweep:main',
            'state_location = bluerov_rl.state_location:main',
        ],
    },
)
