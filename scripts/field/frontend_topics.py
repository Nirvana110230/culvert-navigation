"""ROS 2 recorder discovery and live native frame/stamp verification."""
from collections import OrderedDict
from pathlib import Path
import sys
import time

RAW = {
    '/livox/lidar': 'livox_ros_driver2/msg/CustomMsg',
    '/livox/imu': 'sensor_msgs/msg/Imu',
    '/hik_camera/image_timeshare': 'sensor_msgs/msg/Image',
    '/hik_camera/camera_info_timeshare': 'sensor_msgs/msg/CameraInfo',
    '/hardware_sync/camera_metadata': 'std_msgs/msg/String',
    '/hardware_sync/camera_events': 'std_msgs/msg/String',
    '/hardware_sync/camera_clock': 'std_msgs/msg/String',
}
RECORDER = 'r34_field_raw_recorder'


def check(node, mode):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    if mode == 'subscriptions':
        # rosbag2 --include-unpublished-topics can discover these types before
        # hardware starts. These temporary subscribers never publish any data.
        for topic, msg_type in RAW.items():
            node.create_subscription(get_message(msg_type), topic, lambda _: None,
                                     qos_profile_sensor_data, raw=True)
        def result():
            if any(node.count_publishers(t) for t in RAW):
                raise RuntimeError('设备启动前已存在原始输入发布者')
            ready = [t for t in RAW if any(e.node_name == RECORDER
                     for e in node.get_subscriptions_info_by_topic(t))]
            return {'subscriptions': ready} if len(ready) == len(RAW) else None
    else:
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        pending = OrderedDict()
        paired = []
        def observe(kind, msg):
            if kind == 'scan':
                valid = msg.header.frame_id == 'livo_lidar' and msg.width * msg.height > 0
            else:
                valid = msg.header.frame_id == 'camera_init' and msg.child_frame_id == 'imu'
            if not valid:
                raise ValueError(f'原生 {kind} 坐标系或数据不符')
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp <= 0:
                raise ValueError('原生时戳无效')
            members = pending.setdefault(stamp, set())
            if kind in members:
                raise ValueError(f'重复 {kind} 时戳 {stamp}')
            members.add(kind)
            if len(members) == 2:
                paired.append(stamp)
            if len(pending) > 64:
                pending.popitem(last=False)
        node.create_subscription(Odometry, '/culvert_source/state', lambda msg: observe('state', msg), 10)
        node.create_subscription(PointCloud2, '/culvert_source/scan', lambda msg: observe('scan', msg), 10)
        def result():
            if len(paired) < 5:
                return None
            if any(b <= a for a,b in zip(paired, paired[1:])):
                raise ValueError('原生状态与扫描配对时戳未递增')
            for topic in ('/culvert_source/scan', '/culvert_source/state'):
                publishers = node.get_publishers_info_by_topic(topic)
                if len(publishers) != 1 or publishers[0].node_name != 'laserMapping':
                    raise ValueError(f'原生发布者身份不符 {topic}')
            return {'exact_pair_stamps_ns': paired, 'scan_frame': 'livo_lidar',
                    'state_frames': ['camera_init', 'imu'], 'publisher': '/laserMapping'}
    deadline = time.monotonic() + (20 if mode == 'subscriptions' else 75)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        evidence = result()
        if evidence:
            return evidence
    raise TimeoutError(f'{mode} 超时')


if __name__ == '__main__':
    import json
    import rclpy
    mode, destination = sys.argv[1:]
    rclpy.init(args=[])
    node = rclpy.create_node('r34_frontend_' + mode)
    try:
        evidence = check(node, mode)
        evidence['observed_host_ns'] = time.time_ns()
        Path(destination).write_text(json.dumps(evidence, indent=2))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
