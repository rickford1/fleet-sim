from setuptools import setup

package_name = 'fleet_gui'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rick',
    maintainer_email='rickfriedman@vt.edu',
    description='Desktop window for the fleet dispatcher.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'dispatcher_gui = fleet_gui.dispatcher_gui:main',
        ],
    },
)
