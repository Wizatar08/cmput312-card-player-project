from setuptools import find_packages, setup

package_name = 'arm_kinematics'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kj',
    maintainer_email='kjim@ualberta.ca',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
            'moteus',
        ],
    },
    entry_points={
        'console_scripts': [
            'arm_kinematics = arm_kinematics.arm_kinematics:main',
            'arm_kinematics2dof = arm_kinematics.arm_kinematics2dof:main',
        ],
    },
)
