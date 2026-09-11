"""Exercise HD-map cap selection and the raw-to-filtered command contract."""
import array
import math
import os
import subprocess
import sys
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '196'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from interfaces.msg import ControlCommand, DynamicStatus, EgoPose
from std_msgs.msg import Float32

def main():
    count = 94154
    point = (563.824, -138.249, 42.0)
    rclpy.init()
    node = rclpy.create_node('speed_filter_regression_input')
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    ego_pub = node.create_publisher(EgoPose, '/ego_pose', qos)
    dynamic_pub = node.create_publisher(DynamicStatus, '/dynamic_status', qos)
    command_pub = node.create_publisher(ControlCommand, '/ctrl_cmd', qos)
    caps, filtered = [], []
    node.create_subscription(Float32, '/speed_limit', caps.append, qos)
    node.create_subscription(ControlCommand, '/ctrl_cmd/filterd', filtered.append, qos)
    log = tempfile.TemporaryFile(mode='w+')
    process = subprocess.Popen([
        sys.argv[1], '--ros-args', '-p', f'map_path:={sys.argv[2]}',
        '-p', 'input_timeout_s:=0.5'], stdout=log, stderr=log)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.01, end - time.monotonic()))

    def wait_for(predicate, description, timeout=2):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert process.poll() is None, 'speed filter exited'
            assert time.monotonic() < deadline, description
            spin(.01)

    def ego():
        message = EgoPose()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.x, message.y, message.z = point
        message.heading = .419
        return message

    def dynamic(e, value=8.0, size=None):
        message = DynamicStatus()
        message.header = e.header
        message.speed_cap_mps = array.array('f', [value]) * (
            count if size is None else size)
        return message

    def pair(value=8.0, size=None):
        before = len(caps)
        e = ego()
        ego_pub.publish(e)
        spin(.015)
        dynamic_pub.publish(dynamic(e, value, size))
        expected = 0.0 if size == 1 or not math.isfinite(value) else value
        wait_for(lambda: len(caps) > before and caps[-1].data == expected,
                 f'expected cap {expected}, got {[m.data for m in caps[before:]]}')
        return e

    def command(speed, expected):
        before = len(filtered)
        raw = ControlCommand()
        raw.header.stamp = node.get_clock().now().to_msg()
        raw.header.frame_id = 'base_link'
        raw.steering = .12
        raw.speed = speed
        raw.target_accel = .3
        raw.turn_signal = 2
        command_pub.publish(raw)
        wait_for(lambda: len(filtered) > before,
                 f'no filtered command for raw speed {speed}')
        output = filtered[-1]
        assert abs(output.speed - expected) < 1e-6, (output.speed, expected)
        assert output.header == raw.header
        assert abs(output.steering - raw.steering) < 1e-6
        assert abs(output.target_accel - raw.target_accel) < 1e-6
        assert output.turn_signal == raw.turn_signal

    try:
        wait_for(lambda: node.count_subscribers('/ego_pose') > 0 and
                 node.count_subscribers('/dynamic_status') > 0 and
                 node.count_subscribers('/ctrl_cmd') > 0,
                 'speed filter discovery timed out', 10)

        command(10.0, 0.0)

        # Dynamic may arrive before the exact-stamp Ego sample.
        first = ego()
        before = len(caps)
        dynamic_pub.publish(dynamic(first, 8.0))
        spin(.04)
        assert len(caps) == before
        ego_pub.publish(first)
        wait_for(lambda: len(caps) > before and caps[-1].data == 8.0,
                 'dynamic-before-ego cap was not recovered')

        # The filter only lowers speed; all other command fields are copied.
        command(10.0, 8.0)
        command(5.0, 5.0)

        pair(7.0)
        command(9.0, 7.0)
        pair(size=1)
        command(9.0, 0.0)
        pair(float('nan'))
        command(9.0, 0.0)
        pair(6.0)
        command(9.0, 6.0)

        # A malformed Ego prevents an older location from restoring motion.
        old = ego()
        ego_pub.publish(old)
        spin(.02)
        bad = ego()
        bad.x = float('nan')
        before = len(caps)
        ego_pub.publish(bad)
        wait_for(lambda: len(caps) > before and caps[-1].data == 0.0,
                 'malformed Ego did not revoke the cap')
        dynamic_pub.publish(dynamic(old, 12.0))
        spin(.05)
        command(9.0, 0.0)

        pair(5.0)
        spin(.55)
        command(9.0, 0.0)

        assert process.poll() is None
        print('speed_filter_test: all checks passed')
    except BaseException:
        log.seek(0)
        print(log.read(), file=sys.stderr)
        raise
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        log.close()


if __name__ == '__main__':
    main()
