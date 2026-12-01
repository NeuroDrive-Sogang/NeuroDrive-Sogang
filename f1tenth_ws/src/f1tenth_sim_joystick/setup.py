from setuptools import setup

package_name = 'f1tenth_sim_joystick'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='hub2vu', maintainer_email='hub2vu@example.com', license='MIT',
    description='Unity keyboard to sensor_msgs/msg/Joy adapter.',
    entry_points={'console_scripts': ['sim_joystick = f1tenth_sim_joystick.node:main']},
)
