from glob import glob

from setuptools import setup

package_name = 'f1tenth_sim_sensors'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml']),
                ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
                ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.json')),
                ('share/' + package_name + '/models', glob('models/*.onnx'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='hub2vu', maintainer_email='hub2vu@example.com', license='MIT',
    description='Unity AutoDRIVE telemetry to recorded-layout LiDAR, OAK and VESC messages.',
    entry_points={'console_scripts': [
        'sim_lidar = f1tenth_sim_sensors.lidar_node:main',
        'sim_oak = f1tenth_sim_sensors.oak_node:main',
        'sim_vesc = f1tenth_sim_sensors.vesc_node:main',
        'sim_lane_unet_build = f1tenth_sim_sensors.lane_unet:main',
    ]},
)
