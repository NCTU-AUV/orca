from setuptools import setup

package_name = 'orca_dvl'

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
    maintainer='NCTU-AUV',
    description='Nortek DVL1000 driver: bottom-track (DF21) stream to depth, pressure and temperature topics',
    license='Apache-2.0',
    entry_points={'console_scripts': ['dvl_node = orca_dvl.dvl_node:main']},
)
