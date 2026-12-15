import os

from setuptools import find_packages, setup

package_name = 'sample_vehicle'
target_directories = ("config", "launch", "xacro", "rviz")
data_files = [
    (
        'share/ament_index/resource_index/packages',
        [f'resource/{package_name}'],
    ),
    (os.path.join('share', package_name), ['package.xml']),
]

for target_directory in target_directories:
    for path, _, filenames in os.walk(target_directory):
        if filenames:
            data_files.append(
                (
                    os.path.join('share', package_name, path),
                    [os.path.join(path, filename) for filename in filenames],
                )
            )

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yuki Akimoto',
    maintainer_email='yuki_akimoto@jp.honda',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
