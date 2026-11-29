from setuptools import find_packages, setup

package_name = 'game_logic'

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
    description='Game logic package for blackjack game',
    license='No licence',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'game_logic = game_logic.game_logic_node:main'
        ],
    },
)
