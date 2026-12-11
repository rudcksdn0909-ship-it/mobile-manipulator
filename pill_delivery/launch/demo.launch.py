"""Jetson Orin에서 시연에 필요한 것을 한 번에 켠다. (라즈베리파이 bringup은 따로 켜 둔다)

  ros2 launch pill_delivery demo.launch.py
  ros2 launch pill_delivery demo.launch.py app:=true          # 폰 앱 연결 프로그램도
  ros2 launch pill_delivery demo.launch.py steps:=search,approach,handover,home order:=0

켜는 것: RealSense + 인식 노드, Nav2(지도 포함, RViz 없음), camera_tf, 미션 노드, (app:=true면) app_bridge.
보통은 켜기 전 점검까지 해 주는 ~/pill_ws/run_demo.sh 로 실행한다.
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WS = os.path.expanduser(os.environ.get('PILL_WS') or '~/pill_ws')


def _app_bridge(context):
    if LaunchConfiguration('app').perform(context).lower() not in ('true', '1', 'yes'):
        return []
    exe = os.path.join(get_package_prefix('pill_delivery'), 'lib', 'pill_delivery', 'app_bridge')
    if not os.path.exists(exe):
        return [LogInfo(msg='[demo] app:=true 인데 app_bridge 실행 파일이 없다. 앱 연결 없이 켠다. '
                            '(pill_delivery/app_bridge.py를 넣고 setup.py에 등록한 뒤 다시 빌드)')]
    return [Node(package='pill_delivery', executable='app_bridge', name='app_bridge',
                 output='screen', emulate_tty=True)]


def generate_launch_description():
    here = os.path.join(get_package_share_directory('pill_delivery'), 'launch')
    nav_launch = os.path.join(get_package_share_directory('turtlebot3_manipulation_navigation2'),
                              'launch', 'navigation2.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(WS, 'site', 'site.yaml'),
                              description='장소 설정 (패키지 mission.yaml 위에 덮어쓴다)'),
        DeclareLaunchArgument('map', default_value=os.path.join(WS, 'maps', 'map.yaml')),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(WS, 'site', 'nav2_params.yaml')),
        DeclareLaunchArgument('yolo_model', default_value=os.path.join(WS, 'models', 'best.pt')),
        DeclareLaunchArgument('person_class', default_value='0,1,2',
                              description='best.pt는 0 child, 1 man, 2 woman. yolov8n.pt를 쓰면 0'),
        DeclareLaunchArgument('yolo_device', default_value='0', description="'0' GPU, 'cpu'"),
        DeclareLaunchArgument('marker_size', default_value='0.020'),
        DeclareLaunchArgument('steps', default_value=''),
        DeclareLaunchArgument('order', default_value='-1'),
        DeclareLaunchArgument('app', default_value='false', description='true면 app_bridge도 켠다'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(here, 'orin_perception.launch.py')),
            launch_arguments={
                'marker_size': LaunchConfiguration('marker_size'),
                'yolo_model': LaunchConfiguration('yolo_model'),
                'person_class': LaunchConfiguration('person_class'),
                'yolo_device': LaunchConfiguration('yolo_device'),
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_launch),
            launch_arguments={
                'map_yaml_file': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('nav2_params'),
                'start_rviz': 'false',
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(here, 'mission.launch.py')),
            launch_arguments={
                'config': LaunchConfiguration('config'),
                'steps': LaunchConfiguration('steps'),
                'order': LaunchConfiguration('order'),
            }.items()),
        OpaqueFunction(function=_app_bridge),
    ])
