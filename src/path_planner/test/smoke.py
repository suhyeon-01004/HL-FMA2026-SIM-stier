#!/usr/bin/env python3
import time

import rclpy
from interfaces.msg import EgoStatus, SearchTree
from nav_msgs.msg import Path
from std_msgs.msg import Int64MultiArray

rclpy.init()
node = rclpy.create_node('path_planner_smoke')
qos = rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT)
ego_pub = node.create_publisher(EgoStatus, '/ego_status', qos)
received = {}
node.create_subscription(Int64MultiArray, '/global_path',
                         lambda msg: received.update(global_path=list(msg.data)), qos)
node.create_subscription(Path, '/local_path',
                         lambda msg: received.update(local_path=len(msg.poses)), qos)
node.create_subscription(SearchTree, '/search_tree',
                         lambda msg: received.update(search_tree=len(msg.x)), qos)
end = time.monotonic() + 12.0
while time.monotonic() < end and len(received) != 3:
    stamp = node.get_clock().now().to_msg()
    ego = EgoStatus()
    ego.header.stamp = stamp
    ego.header.frame_id = 'map'
    ego.x = 1310.8181869042573
    ego.y = 464.3317253840755
    ego.z = 55.6582
    ego.heading = 1.6163835510748603
    ego.speed = 5.0
    ego_pub.publish(ego)
    rclpy.spin_once(node, timeout_sec=0.1)
node.destroy_node()
rclpy.shutdown()
assert set(received) == {'global_path', 'local_path', 'search_tree'}, received
assert received['global_path'], received
assert received['local_path'] > 1, received
assert received['search_tree'] == received['local_path'], received
