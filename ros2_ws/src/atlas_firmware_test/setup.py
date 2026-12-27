from setuptools import setup

package_name = 'atlas_firmware_test'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='ATLAS Team',
    maintainer_email='atlas@example.com',
    description='Fake ESP32, real serial bridge, wander search, and lidar follow nodes for ATLAS',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fake_esp32_node = atlas_firmware_test.fake_esp32_node:main',
            'esp32_serial_bridge = atlas_firmware_test.esp32_serial_bridge:main',
            'wander_search_node = atlas_firmware_test.wander_search_node:main',
            'lidar_follow_node = atlas_firmware_test.lidar_follow_node:main',
        ],
    },
)
