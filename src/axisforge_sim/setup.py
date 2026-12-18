from setuptools import find_packages, setup

package_name = 'axisforge_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(include=[package_name, package_name + '.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Abdul Shahzeb',
    maintainer_email='z5311131@ad.unsw.edu.au',
    description='Simulated UR trajectory controller for running AxisForge against Isaac Sim.',
    license='OpenSSL',
    entry_points={
        'console_scripts': [
            'ur_sim_driver = axisforge_sim.ur_sim_driver:main',
        ],
    },
)
