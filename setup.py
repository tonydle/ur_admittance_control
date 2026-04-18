from setuptools import find_packages, setup


package_name = 'ur_admittance_control'


setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/rviz', ['rviz/view_robot_with_wrench.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tony',
    maintainer_email='tonyle98@outlook.com',
    description='Admittance control demo nodes for Universal Robots with MoveIt Servo.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'adm_control = ur_admittance_control.adm_control:main',
            'force_sim_keyboard = ur_admittance_control.force_sim_keyboard:main',
        ],
    },
)
