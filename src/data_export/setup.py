from setuptools import setup

package_name = 'data_export'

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
    description='Standardized rosbag2 to CSV and metadata schema exporter',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bag_to_csv = data_export.bag_to_csv:main',
        ],
    },
)
