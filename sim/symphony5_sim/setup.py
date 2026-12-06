from glob import glob

from setuptools import setup

PACKAGE_NAME = 'symphony5_sim'

setup(
    name=PACKAGE_NAME,
    version='0.1.0',
    packages=[PACKAGE_NAME],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE_NAME]),
        ('share/' + PACKAGE_NAME, ['package.xml']),
        ('share/' + PACKAGE_NAME + '/urdf', glob('urdf/*.urdf')),
        ('share/' + PACKAGE_NAME + '/meshes', glob('meshes/*.stl')),
        ('share/' + PACKAGE_NAME + '/models/robotiq_2f85', glob('models/robotiq_2f85/*.xml') + ['models/robotiq_2f85/LICENSE']),
        ('share/' + PACKAGE_NAME + '/models/robotiq_2f85/assets', glob('models/robotiq_2f85/assets/*.stl')),
        ('share/' + PACKAGE_NAME + '/launch', glob('launch/*.launch.py')),
        ('share/' + PACKAGE_NAME + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='심포니 5 URDF, RViz 확인, MuJoCo 시뮬레이터 연결',
    license='MIT',
    entry_points={'console_scripts': []},
)
