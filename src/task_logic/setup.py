from setuptools import setup

package_name = 'task_logic'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UTIA Robotic Group',
    maintainer_email='utia@cas.cz',
    description='Autonomous waypoint navigation and drilling state machine',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mission_controller = task_logic.mission_controller:main',
        ],
    },
)
