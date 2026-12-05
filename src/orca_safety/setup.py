from setuptools import setup

package_name = 'orca_safety'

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
    description='Safety nodes: kill switch (hall sensor on GPIO, disarms the FC)',
    license='Apache-2.0',
    entry_points={'console_scripts': ['kill_switch = orca_safety.kill_switch:main']},
)
