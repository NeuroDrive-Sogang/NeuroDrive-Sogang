from setuptools import find_packages, setup

package_name = 'clean_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='clean_ws',
    maintainer_email='clean_ws@example.com',
    description='clean_ws simulation-only nodes: one folder per node (unity_vesc, sim_truth, sim_bev, teacher)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'unity_vesc = clean_sim.unity_vesc.node:main',
            'sim_truth = clean_sim.sim_truth.node:main',
            'sim_bev = clean_sim.sim_bev.node:main',
            'teacher = clean_sim.teacher.node:main',
        ],
    },
)
