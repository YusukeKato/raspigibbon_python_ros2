from glob import glob
from setuptools import setup

name = 'raspigibbon_python_ros2'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'LICENSE', 'README.md']),
        *[('share/' + name + '/' + folder, glob(folder + '/' + pattern))
          for folder, pattern in [('launch', '*.launch.py'), ('config', '*.*'), ('urdf', '*.xacro')]],
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    maintainer='YusukeKato',
    maintainer_email='yusukekato.contact@gmail.com',
    description='RasPiGibbon arm control and four-axis MoveIt planning.',
    license='MIT',
    entry_points={'console_scripts': [
        'arm_controller = raspigibbon_python_ros2.controller:main',
        'pose_goal = raspigibbon_python_ros2.pose_goal:main',
        'move_to_pose_example = raspigibbon_python_ros2.move_to_pose_example:main',
    ]},
)
