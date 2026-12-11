"""카메라 장착 위치를 TF로 낸다 (노트북에서 실행).

mission.yaml의 camera 항목을 읽어 link5 -> d435_optical 고정 변환을 방송한다.
카메라 드라이버(realsense2_camera)의 TF는 쓰지 않는다. 터틀봇 URDF에 이미 camera_link가 있어
이름이 겹치기 때문이다.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from . import config, core


class CameraTf(Node):

    def __init__(self):
        super().__init__('camera_tf')
        path = self.declare_parameter('config', '').value
        cam = config.load(path or None)['camera']
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = cam['parent']
        msg.child_frame_id = cam['frame']
        (msg.transform.translation.x, msg.transform.translation.y,
         msg.transform.translation.z) = (float(v) for v in cam['xyz'])
        (msg.transform.rotation.x, msg.transform.rotation.y,
         msg.transform.rotation.z, msg.transform.rotation.w) = core.camera_optical_quat(
             [float(v) for v in cam['rpy']])
        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(msg)
        self.get_logger().info('%s -> %s  xyz=%s rpy=%s' % (cam['parent'], cam['frame'], cam['xyz'], cam['rpy']))


def main():
    rclpy.init()
    node = CameraTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
