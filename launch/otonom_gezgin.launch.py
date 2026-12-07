import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    paket_dizini = get_package_share_directory('otonom_gezgin_py')
    turtlebot_gazebo_dizini = get_package_share_directory('turtlebot3_gazebo')

    parametre_dosyasi = os.path.join(paket_dizini, 'config', 'parametreler.yaml')

    # Yerel modellerle 2 saniyede açılan çok engelli geniş arena
    gazebo_baslat = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(turtlebot_gazebo_dizini, 'launch', 'turtlebot3_dqn_stage4.launch.py')
        )
    )

    otonom_dugum = Node(
        package='otonom_gezgin_py',
        executable='engel_kacici',
        name='engel_kacici',
        output='screen',
        parameters=[parametre_dosyasi]
    )

    return LaunchDescription([
        gazebo_baslat,
        otonom_dugum
    ])
