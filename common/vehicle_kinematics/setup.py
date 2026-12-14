from setuptools import find_packages, setup

package_name = 'vehicle_kinematics'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Shared vehicle kinematics helpers',
    license='Apache-2.0',
    tests_require=['pytest'],
)
