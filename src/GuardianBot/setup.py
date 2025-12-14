from setuptools import find_packages, setup

package_name = 'GuardianBot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='simone-wsl',
    maintainer_email='simone-wsl@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lidar_detection = GuardianBot.lidar_detection:main',
            'mic_detection = GuardianBot.mic_detection:main',
            'mic_navigation = GuardianBot.mic_navigation:main',
            'mic_stream = GuardianBot.mic_stream:main',
            'speech_text = GuardianBot.speech_to_text_V2:main',
            'obstacle_avoidance= GuardianBot.obstacle_avoidance:main',
            'patrol= GuardianBot.patrol:main',
            'driving_no_patrol= GuardianBot.driving_no_patrol:main',
            'driving_no_patrol2= GuardianBot.driving_no_patrol2:main',
            'driving_no_patrol_V2= GuardianBot.driving_no_patrol_V2:main',
            'yolo_detection= GuardianBot.yolo_detection:main',
            'testing_driving= GuardianBot.testing_driving:main',
        ],
    },
)
