from setuptools import find_packages, setup
from common_python.setup_util import get_data_files

package_name = 'sample_simulator'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=get_data_files(package_name, ("models", "launch", "worlds")),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='masayaokada',
    maintainer_email='masayaokada@jp.honda',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'traffic_light_controller = sample_simulator.traffic_light_controller:main',
            'rear_caster_lag = sample_simulator.rear_caster_lag:main',
            'simulated_encoder = sample_simulator.simulated_encoder:main',
            'odom_to_gazebo_bridge = sample_simulator.odom_to_gazebo_bridge:main',
        ],
    },
)
