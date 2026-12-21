from setuptools import find_packages, setup

package_name = 'arise_ergo_core'

setup(
    name=package_name,
    version='2.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),  # Register your package
        ('share/' + package_name, ['package.xml']),  # Ensure package.xml is installed
    ],
    install_requires=['setuptools'],  # Ensure setuptools is available
    zip_safe=True,
    maintainer='arise',
    maintainer_email='mario.corsanici@gmail.com',
    description='ARISE Ergo: joint angles, RULA/REBA scores, alerts and the Orion bridge, per ROS4HRI body',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ergodata_calculator = arise_ergo_core.ergodata_calculator_node:main',
            'rula_calculator = arise_ergo_core.rula_calculator_node:main',
            'reba_calculator = arise_ergo_core.reba_calculator_node:main',
            'orion_bridge = arise_ergo_core.orion_bridge:main',
            'body_selector = arise_ergo_core.body_selector_node:main',
            'ergo_alert = arise_ergo_core.ergo_alert_node:main',
            'ergo_advisor = arise_ergo_core.ergo_advisor_node:main',
            'record_publisher = arise_ergo_core.record_publisher_node:main',
            'ergo_robot_reaction = arise_ergo_core.ergo_robot_reaction_node:main',
        ],
    },
)
