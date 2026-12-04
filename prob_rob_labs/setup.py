from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'prob_rob_labs'

launch_files = glob('launch/*_launch.py') + \
    glob('launch/*_launch.xml') + \
    glob('launch/*.yaml') + \
    glob('launch/*.yml')

data_files=[
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    (os.path.join('share', package_name, 'launch'), launch_files),
]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='src', exclude=['test']),
    package_dir={'': 'src'},
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ilija Hadzic',
    maintainer_email='ih2435@columbia.edu',
    description='Prob Rob Labs',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lab2 = lab2.lab2:main',
            'lab3 = lab3.lab3:main',
            'door_calibration = lab3.door_calibration:main',
            'door_estimator = lab3.door_estimator:main',
            'twist_calibration = lab4.twist_calibration:main',
            'ekf_odometry = lab4.ekf_odometry:main',
            'ekf_odom_metric = lab4.ekf_odom_metric:main',
            'landmark_center_processor = lab5.landmark_center_processor:main',
            'landmark_measurement_processor = lab5.landmark_measurement_processor:main',
            'measurement_error_logger = lab5.measurement_error_logger:main',
            'ekf_localization = lab6.ekf_localization:main',
            'ekf_error = lab6.ekf_error:main',
            'map_odom_broadcaster = lab6.map_odom_broadcaster:main',
            'gz_twist_publisher = gz_twist_publisher.gz_twist_publisher:main',
            'image_mean_feature_x = image_mean_feature_x.image_mean_feature_x:main',
            'flaky_door_opener = flaky_door_opener.flaky_door_opener:main',
            'gz_pose_publisher = gz_pose_publisher.gz_pose_publisher:main',
            'cmd_vel_noise_injector = cmd_vel_noise_injector.cmd_vel_noise_injector:main',
        ],
    }
)
