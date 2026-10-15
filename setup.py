from setuptools import find_packages, setup

package_name = 'ergo_pkg_py'

setup(
    name=package_name,
    version='0.0.0',
    # packages=find_packages(include=['ergo_pkg_py', 'lib', 'lib.*']),  # Include 'lib' and its submodules
    packages=find_packages(exclude=['test']),
    # package_dir={
    #     'lib': 'lib',  # Declares "lib" as a package
    # },
    package_dir={}, # LEAVE IT EMPTY or remove it entirely
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),  # Register your package
        ('share/' + package_name, ['package.xml']),  # Ensure package.xml is installed
    ],
    install_requires=['setuptools'],  # Ensure setuptools is available
    zip_safe=True,
    maintainer='arise',
    maintainer_email='mario.corsanici@gmail.com',
    description='Ergo data processing for RULA score calculation',  # Replace TODO with actual description
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ergodata_calculator = ergo_pkg_py.ergodata_calculator_node:main',
            'rula_calculator = ergo_pkg_py.rula_calculator_node:main',
            'reba_calculator = ergo_pkg_py.reba_calculator_node:main',
            'orion_bridge = ergo_pkg_py.orion_bridge:main',
            'body_selector = ergo_pkg_py.body_selector_node:main',
            'ergo_alert = ergo_pkg_py.ergo_alert_node:main',
            'ergo_advisor = ergo_pkg_py.ergo_advisor_node:main',
        ],
    },
)
