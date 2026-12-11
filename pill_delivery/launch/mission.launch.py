"""노트북에서 실행. 카메라 TF와 미션 노드를 띄운다.

  ros2 launch pill_delivery mission.launch.py
  ros2 launch pill_delivery mission.launch.py run_mission:=false          # 카메라 TF만 (tool 명령을 쓸 때)
  ros2 launch pill_delivery mission.launch.py steps:=align,pick,backoff   # 일부 단계만
  ros2 launch pill_delivery mission.launch.py steps:=pick order:=2 z_offset:=0.045   # 집기만, 높이 바꿔서
  ros2 launch pill_delivery mission.launch.py steps:=align,pick,backoff,search,approach,handover order:=0 no_nav:=true
  ros2 launch pill_delivery mission.launch.py config:=/home/me/my.yaml    # 다른 설정 파일(바꿀 값만 적어도 된다)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = LaunchConfiguration('config')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='',
                              description='설정 파일 경로. 비우면 패키지의 config/mission.yaml'),
        DeclareLaunchArgument('steps', default_value='',
                              description='실행할 단계(쉼표 구분). 비우면 전부'),
        DeclareLaunchArgument('order', default_value='-1',
                              description='0 이상이면 그 번호를 한 번 처리하고 끝낸다'),
        DeclareLaunchArgument('z_offset', default_value='',
                              description='비우면 설정 파일 값. 숫자(m)면 grasp.z_offset 대신 사용'),
        DeclareLaunchArgument('no_nav', default_value='false',
                              description='true면 지도(Nav2) 없이: 제자리 탐색 + 직접 접근 (시험용)'),
        DeclareLaunchArgument('run_mission', default_value='true'),
        DeclareLaunchArgument('camera_tf', default_value='true'),
        Node(package='pill_delivery', executable='camera_tf', name='camera_tf', output='screen',
             parameters=[{'config': ParameterValue(config, value_type=str)}],
             condition=IfCondition(LaunchConfiguration('camera_tf'))),
        Node(package='pill_delivery', executable='mission', name='pill_mission', output='screen',
             emulate_tty=True,
             parameters=[{'config': ParameterValue(config, value_type=str),
                          'steps': ParameterValue(LaunchConfiguration('steps'), value_type=str),
                          'order': ParameterValue(LaunchConfiguration('order'), value_type=int),
                          'z_offset': ParameterValue(LaunchConfiguration('z_offset'), value_type=str),
                          'no_nav': ParameterValue(LaunchConfiguration('no_nav'), value_type=bool)}],
             condition=IfCondition(LaunchConfiguration('run_mission'))),
    ])
