"""미션 실행 노드.

/order (std_msgs/Int32)로 마커 번호가 들어오면 그 약통을 집어 사람에게 가져다준다.

파라미터
  config : 설정 파일 경로. 비우면 패키지에 든 config/mission.yaml.
           장소 값만 담은 파일(~/pill_ws/site/site.yaml)을 주면 기본 설정 위에 덮어쓴다
  steps  : 실행할 단계. 쉼표로 구분. 비우면 전부
           go_shelf, align, pick, backoff, search, approach, handover, home
  order  : 0 이상이면 시작하자마자 그 번호를 한 번 처리하고 끝낸다
  no_nav : true면 지도(Nav2) 없이. search는 제자리 한 바퀴, approach는 카메라로 보며 직진 (시험용)
  z_offset : 비우면 설정 파일 값. 숫자(m)를 주면 모든 마커에 그 값을 쓴다 (시험용, z_offset_by_marker보다 우선)
"""
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from . import config
from .mission import ALL_STEPS, Mission
from .robot_io import MissionAbort, Robot

NAV_STEPS = {'go_shelf', 'search', 'approach', 'home'}


def parse_steps(text):
    text = (text or '').strip()
    if not text or text == 'all':
        return ALL_STEPS
    steps = tuple(s.strip() for s in text.split(',') if s.strip())
    bad = [s for s in steps if s not in ALL_STEPS]
    if bad:
        raise ValueError('모르는 단계: %s (가능: %s)' % (', '.join(bad), ', '.join(ALL_STEPS)))
    return steps


def wait_ready(robot, need_nav, need_perception=True):
    """준비될 때까지 5초마다 부족한 것을 알려준다."""
    last = 0.0
    while rclpy.ok():
        probs = robot.problems(need_nav=need_nav, need_perception=need_perception)
        if not probs:
            return True
        if time.monotonic() - last > 5.0:
            last = time.monotonic()
            for p in probs:
                robot.get_logger().warn('대기 중: ' + p)
        time.sleep(0.5)
    return False


def main():
    # Ctrl-C를 직접 받아서, 끝내기 전에 이동 취소와 정지 명령을 보낸다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        robot = Robot()
        cfg = robot.cfg
        steps = parse_steps(robot.declare_parameter('steps', '').value)
        order_once = int(robot.declare_parameter('order', -1).value)
        cfg['no_nav'] = bool(robot.declare_parameter('no_nav', False).value)
        z_text = str(robot.declare_parameter('z_offset', '').value).strip()
        if z_text:
            z = float(z_text)
            if not -0.05 <= z <= 0.15:
                raise ValueError('z_offset %.3f m는 범위(-0.05 ~ 0.15) 밖이다' % z)
            robot.get_logger().warn('z_offset: 설정값 %.3f 대신 %.3f m 사용'
                                    % (cfg['grasp']['z_offset'], z))
            cfg['grasp']['z_offset'] = z
            cfg['grasp']['z_offset_by_marker'] = {}
    except Exception as e:
        print('설정 오류: %s' % e, file=sys.stderr)
        rclpy.shutdown()
        return 1

    need_nav = bool(NAV_STEPS & set(steps)) and not cfg['no_nav']
    if cfg['no_nav']:
        bad = {'go_shelf', 'home'} & set(steps)
        if bad:
            print('no_nav에서는 %s 단계를 쓸 수 없다 (지도가 필요)' % ', '.join(sorted(bad)), file=sys.stderr)
            rclpy.shutdown()
            return 1
        robot.get_logger().warn('지도 없이 실행: 사람 찾기는 제자리 한 바퀴, 접근은 카메라로 보며 직진 (장애물 회피 없음)')
    try:
        robot.set_state('STARTING')
        robot.set_mode('idle')
        robot.log('단계: %s' % ', '.join(steps))
        if need_nav:
            for w in config.site_warnings(cfg):
                robot.get_logger().warn('장소 설정: ' + w)
        if not wait_ready(robot, need_nav):
            return 0
        if need_nav and cfg['initial_pose'].get('set', False):
            ip = cfg['initial_pose']
            robot.log('초기 위치 전송: (%.2f, %.2f, %.2f)' % (ip['x'], ip['y'], ip['yaw']))
            if not robot.set_initial_pose(ip['x'], ip['y'], ip['yaw']):
                robot.get_logger().error('초기 위치를 보냈지만 map -> base_footprint 가 안 생긴다. '
                                         'Nav2(AMCL)와 지도를 확인한다')
        if need_nav:
            while rclpy.ok() and robot.pose_in_map() is None:
                robot.get_logger().warn('지도에서 로봇 위치를 기다리는 중 (RViz의 2D Pose Estimate)',
                                        throttle_duration_sec=5.0)
                time.sleep(0.5)

        mission = Mission(robot, cfg)
        robot.clear_orders()
        robot.set_state('IDLE')
        robot.log('준비 완료. 요청 대기: ros2 run pill_delivery tool order <마커번호>')
        while rclpy.ok():
            marker_id = order_once if order_once >= 0 else robot.next_order(0.5)
            if marker_id is None:
                continue
            robot.abort.clear()
            try:
                ok = mission.run_order(marker_id, steps)
                robot.log('결과: %s%s' % ('성공' if ok else '실패',
                                         '' if ok else ' - ' + mission.reason))
            except MissionAbort:
                if not rclpy.ok():
                    break
                robot.stop()
                robot.set_mode('idle')
                robot.set_state('ABORTED')
                robot.get_logger().warn('미션을 중단했다. 팔과 그리퍼는 그 자리에 둔다')
                robot.abort.clear()
                robot.clear_orders()
            if order_once >= 0:
                break
            robot.set_state('IDLE')
    except (KeyboardInterrupt, MissionAbort):
        pass
    finally:
        robot.close()
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
