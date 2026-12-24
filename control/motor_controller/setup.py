from setuptools import find_packages, setup
from common_python.setup_util import get_data_files

package_name = 'motor_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=get_data_files(package_name, ("config", "launch",)),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='masayaokada',
    maintainer_email='masayaokada@jp.honda',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_controller=motor_controller.motor_controller:main',
            'motor_controller_current_mode = motor_controller.motor_controller_current_mode:main',
            'motor_controller_feedforward = motor_controller.motor_controller_feedforward:main',
            'controller_speed_mode = motor_controller.controller_speed_mode:main',
            'motor_controller_throttle = motor_controller.motor_controller_throttle:main',
        ],
    },
)
