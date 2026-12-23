from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'cleaning_robot_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # + модели, миры и launch-файлы
        (os.path.join('share', package_name, 'models', 'cleaning_robot'),
            glob('models/cleaning_robot/model.*')),
        (os.path.join('share', package_name, 'models', 'cleaning_room'),
            glob('models/cleaning_room/model.*')),
        (os.path.join('share', package_name, 'models', 'table'),
            glob('models/table/model.*')),
        (os.path.join('share', package_name, 'models', 'wardrobe'),
            glob('models/wardrobe/model.*')),
        (os.path.join('share', package_name, 'models', 'cabinet'),
            glob('models/cabinet/model.*')),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.rviz')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='alksndr',
    maintainer_email='alksndr@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'cleaning_controller = cleaning_robot_py.cleaning_controller:main',
        ],
    },
)
