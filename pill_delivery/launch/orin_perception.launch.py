"""Jetson Orin Nano에서 실행. D435i 드라이버와 인식 노드를 띄운다.

  ros2 launch pill_delivery orin_perception.launch.py
  ros2 launch pill_delivery orin_perception.launch.py use_realsense:=false   # 드라이버를 따로 띄웠을 때
  ros2 launch pill_delivery orin_perception.launch.py yolo_model:=/home/me/best.pt

드라이버 버전에 따라 해상도 인자 이름이 달라서 두 가지 이름을 모두 넘긴다
(4.54 이하: rgb_camera.profile / 4.55 이상: rgb_camera.color_profile).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    profile = LaunchConfiguration('profile')
    args = [
        DeclareLaunchArgument('use_realsense', default_value='true'),
        DeclareLaunchArgument('profile', default_value='848x480x15',
                              description='컬러와 뎁스 해상도x프레임수'),
        DeclareLaunchArgument('color_topic', default_value='/d435/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/d435/aligned_depth_to_color/image_raw'),
        DeclareLaunchArgument('info_topic', default_value='/d435/color/camera_info'),
        DeclareLaunchArgument('camera_frame', default_value='d435_optical',
                              description='mission.yaml의 camera.frame과 같아야 한다'),
        DeclareLaunchArgument('marker_size', default_value='0.025', description='마커 검은 테두리 한 변 (m)'),
        DeclareLaunchArgument('dictionary', default_value='DICT_4X4_50'),
        DeclareLaunchArgument('yolo_model', default_value='yolov8n.pt',
                              description='사람을 찾는 모델. 사람 클래스 번호는 person_class로 준다 (COCO는 0)'),
        DeclareLaunchArgument('person_class', default_value='0',
                              description="사람으로 볼 클래스 번호. 여러 개면 쉼표로 ('0,1,2')"),
        DeclareLaunchArgument('yolo_conf', default_value='0.5'),
        DeclareLaunchArgument('yolo_imgsz', default_value='416'),
        DeclareLaunchArgument('yolo_device', default_value='', description="'' 자동, 'cpu', '0'"),
        DeclareLaunchArgument('mode', default_value='idle', description='시작 모드: idle|aruco|person|both'),
    ]

    actions = []
    try:
        rs_launch = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            condition=IfCondition(LaunchConfiguration('use_realsense')),
            launch_arguments={
                'camera_name': 'd435',
                'camera_namespace': '',
                'enable_color': 'true',
                'enable_depth': 'true',
                'enable_infra1': 'false',
                'enable_infra2': 'false',
                'enable_gyro': 'false',
                'enable_accel': 'false',
                'align_depth.enable': 'true',
                'pointcloud.enable': 'false',
                'publish_tf': 'false',
                'rgb_camera.profile': profile,
                'rgb_camera.color_profile': profile,
                'depth_module.profile': profile,
                'depth_module.depth_profile': profile,
            }.items()))
    except PackageNotFoundError:
        actions.append(LogInfo(msg='realsense2_camera 패키지가 없다. 드라이버 없이 인식 노드만 띄운다.'))

    actions.append(Node(
        package='pill_delivery', executable='perception', name='perception', output='screen',
        emulate_tty=True,
        parameters=[{
            'color_topic': LaunchConfiguration('color_topic'),
            'depth_topic': LaunchConfiguration('depth_topic'),
            'info_topic': LaunchConfiguration('info_topic'),
            'camera_frame': LaunchConfiguration('camera_frame'),
            'marker_size': ParameterValue(LaunchConfiguration('marker_size'), value_type=float),
            'dictionary': LaunchConfiguration('dictionary'),
            'yolo_model': LaunchConfiguration('yolo_model'),
            'person_class': ParameterValue(LaunchConfiguration('person_class'), value_type=str),
            'yolo_conf': ParameterValue(LaunchConfiguration('yolo_conf'), value_type=float),
            'yolo_imgsz': ParameterValue(LaunchConfiguration('yolo_imgsz'), value_type=int),
            'yolo_device': ParameterValue(LaunchConfiguration('yolo_device'), value_type=str),
            'mode': LaunchConfiguration('mode'),
        }]))
    return LaunchDescription(args + actions)
