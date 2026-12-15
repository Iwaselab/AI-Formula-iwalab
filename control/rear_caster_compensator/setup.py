from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'rear_caster_compensator'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            [f'resource/{package_name}'],
        ),
        (f'share/{package_name}', ['package.xml']),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description=(
        'MPC command compensation using rear caster and drive-wheel feedback'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rear_caster_compensator = '
            'rear_caster_compensator.rear_caster_compensator:main',
        ],
    },
)
