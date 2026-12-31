from setuptools import setup

package_name = 'validation'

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
    description='Scenario metric evaluation and acceptance checklist validation',
    license='MIT',
    entry_points={
        'console_scripts': [
            'evaluate_run = validation.evaluate_run:main',
        ],
    },
)
