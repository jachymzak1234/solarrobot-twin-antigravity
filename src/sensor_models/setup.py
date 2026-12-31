from setuptools import setup

package_name = 'sensor_models'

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
    description='Synthetic GNSS and IMU nodes',
    license='MIT',
    entry_points={
        'console_scripts': [
            'synthetic_sensors = sensor_models.synthetic_sensors:main',
            'state_estimator = sensor_models.state_estimator:main',
        ],
    },
)
