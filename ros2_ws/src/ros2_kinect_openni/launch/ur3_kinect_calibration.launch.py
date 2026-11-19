import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    easy_handeye_dir = get_package_share_directory('easy_handeye2')
    
    # Chama o script de calibração do easy_handeye2
    calibrate_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(easy_handeye_dir, 'launch', 'calibrate.launch.py')),
        launch_arguments={
            'calibration_type': 'eye_on_base',
            'name': 'ur3_kinect_calib',
            'robot_base_frame': 'base_link',          # Verifique se este é o frame da base do seu UR3
            'robot_effector_frame': 'tool0',          # Referencial onde a placa do marcador está colada
            'tracking_base_frame': 'camera_link',     # Referencial de origem do Kinect
            'tracking_marker_frame': 'aruco_marker',  # Referencial que será publicado pelo aruco_ros
            'freehand_robot_movement': 'false',
        }.items()
    )

    return LaunchDescription([
        calibrate_launch
    ])