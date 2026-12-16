#!/usr/bin/env python3
import sys
import os
import json
import time
import inspect
import threading
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Pose, PoseStamped, PoseArray, TransformStamped
from tf2_ros import TransformBroadcaster

sys.path.insert(0, os.path.expanduser('~/wp1_natnet'))
from NatNetClient import NatNetClient


def convert_y_up_to_z_up(pos, quat):
    px, py, pz = pos
    qx, qy, qz, qw = quat
    return (px, -pz, py), (qx, -qz, qy, qw)


class NatNetROS2Bridge(Node):
    def __init__(self):
        super().__init__('natnet_ros2_bridge')

        self.declare_parameter('server_ip', '10.8.9.191')
        self.declare_parameter('client_ip', '0.0.0.0')
        self.declare_parameter('use_multicast', False)
        self.declare_parameter('motive_y_up', False)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('world_frame', 'world')
        # Map Motive Streaming IDs -> clean ROS topic/TF names (edit to match Motive Assets pane)
        self.declare_parameter('rb_names_json', '{"1017": "Left_hand", "1018": "Right_hand", "1015": "Front", "1016": "Head_marker"}')

        self.server_ip = self.get_parameter('server_ip').value
        self.client_ip = self.get_parameter('client_ip').value
        self.use_multicast = bool(self.get_parameter('use_multicast').value)
        self.motive_y_up = bool(self.get_parameter('motive_y_up').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.world_frame = self.get_parameter('world_frame').value
        raw_map = json.loads(self.get_parameter('rb_names_json').value)
        self.rb_names = {int(k): str(v) for k, v in raw_map.items()}

        self.qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.rb_pubs = {}
        self.skel_pubs = {}
        self.tf_broadcaster = TransformBroadcaster(self)

        self._lock = threading.Lock()
        self._latest_rbs = {}
        self._latest_skels = {}
        self._frame_count = 0
        self._dropped_frames = 0
        self._last_frame_num = None
        self._last_rx_time = None
        self._dt_samples_ms = []
        self._last_log_time = time.monotonic()

        self.client = NatNetClient()
        self.client.set_server_address(self.server_ip)
        self.client.set_client_address(self.client_ip)
        self.client.set_use_multicast(self.use_multicast)
        if hasattr(self.client, 'set_print_level'):
            self.client.set_print_level(0)

        self.client.rigid_body_listener = self._on_rigid_body
        if hasattr(self.client, 'new_frame_with_data_listener'):
            self.client.new_frame_with_data_listener = self._on_new_frame_with_data
        else:
            self.client.new_frame_listener = self._on_new_frame

        sig = inspect.signature(self.client.run)
        ok = self.client.run('c') if len(sig.parameters) >= 1 else self.client.run()
        if not ok:
            self.get_logger().error(f'Failed to start NatNet client for {self.server_ip}')
        else:
            mode = 'Multicast' if self.use_multicast else 'Unicast'
            self.get_logger().info(f'NatNet bridge connected ({mode}) to {self.server_ip}')

        self.timer = self.create_timer(1.0 / 240.0, self._publish_latest)

    def _rb_name(self, rb_id):
        return self.rb_names.get(rb_id, f'rb_{rb_id}')

    def _record_frame_timing(self, frame_num=None):
        now_t = time.monotonic()
        self._frame_count += 1
        if self._last_rx_time is not None:
            self._dt_samples_ms.append((now_t - self._last_rx_time) * 1000.0)
        self._last_rx_time = now_t
        if frame_num is not None:
            if self._last_frame_num is not None and frame_num > self._last_frame_num + 1:
                self._dropped_frames += (frame_num - self._last_frame_num - 1)
            self._last_frame_num = frame_num

    def _on_rigid_body(self, rb_id, position, rotation):
        if self.motive_y_up:
            position, rotation = convert_y_up_to_z_up(position, rotation)
        with self._lock:
            self._latest_rbs[rb_id] = (position, rotation)

    def _on_new_frame_with_data(self, data_dict):
        with self._lock:
            frame_num = data_dict.get('frame_number') if isinstance(data_dict, dict) else None
            mocap_data = data_dict.get('mocap_data') if isinstance(data_dict, dict) else data_dict
            if frame_num is None and getattr(mocap_data, 'prefix_data', None) is not None:
                frame_num = getattr(mocap_data.prefix_data, 'frame_number', None)
            self._record_frame_timing(frame_num)

            skel_data = getattr(mocap_data, 'skeleton_data', None)
            if skel_data is not None and getattr(skel_data, 'skeleton_list', None):
                for skel in skel_data.skeleton_list:
                    bones = []
                    for b in skel.rigid_body_list:
                        pos, rot = b.pos, b.rot
                        if self.motive_y_up:
                            pos, rot = convert_y_up_to_z_up(pos, rot)
                        bones.append((pos, rot))
                    self._latest_skels[skel.id_num] = bones

    def _on_new_frame(self, data_dict):
        with self._lock:
            frame_num = data_dict.get('frame_number') if isinstance(data_dict, dict) else None
            self._record_frame_timing(frame_num)

    def _publish_latest(self):
        with self._lock:
            rbs = dict(self._latest_rbs)
            skels = dict(self._latest_skels)
            self._latest_rbs.clear()
            self._latest_skels.clear()

        now_msg = self.get_clock().now().to_msg()

        for rb_id, (pos, rot) in rbs.items():
            name = self._rb_name(rb_id)
            if rb_id not in self.rb_pubs:
                topic = f'/optitrack/{name}/pose'
                self.rb_pubs[rb_id] = self.create_publisher(PoseStamped, topic, self.qos)
                self.get_logger().info(f'Discovered Rigid Body {rb_id} ({name}) -> {topic}')

            msg = PoseStamped()
            msg.header.stamp = now_msg
            msg.header.frame_id = self.world_frame
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, pos)
            msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = map(float, rot)
            self.rb_pubs[rb_id].publish(msg)

            if self.publish_tf:
                t = TransformStamped()
                t.header.stamp = now_msg
                t.header.frame_id = self.world_frame
                t.child_frame_id = f'optitrack_{name}'
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, pos)
                t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, rot)
                self.tf_broadcaster.sendTransform(t)

        for skel_id, bones in skels.items():
            if skel_id not in self.skel_pubs:
                topic = f'/optitrack/skeleton_{skel_id}/bones'
                self.skel_pubs[skel_id] = self.create_publisher(PoseArray, topic, self.qos)
                self.get_logger().info(f'Discovered Skeleton {skel_id} ({len(bones)} bones) -> {topic}')

            arr = PoseArray()
            arr.header.stamp = now_msg
            arr.header.frame_id = self.world_frame
            for pos, rot in bones:
                p = Pose()
                p.position.x, p.position.y, p.position.z = map(float, pos)
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, rot)
                arr.poses.append(p)
            self.skel_pubs[skel_id].publish(arr)

        now_t = time.monotonic()
        elapsed = now_t - self._last_log_time
        if elapsed >= 5.0:
            with self._lock:
                hz = self._frame_count / elapsed
                drops = self._dropped_frames
                dts = self._dt_samples_ms
                self._frame_count = 0
                self._dropped_frames = 0
                self._dt_samples_ms = []
            self._last_log_time = now_t
            if dts:
                arr = np.array(dts)
                self.get_logger().info(
                    f'NatNet: {hz:.1f} Hz | dt mean={arr.mean():.2f} ms, p99={np.percentile(arr, 99):.2f} ms '
                    f'| drops={drops} | RBs={len(self.rb_pubs)} | Skels={len(self.skel_pubs)}'
                )
            else:
                self.get_logger().info(f'NatNet: {hz:.1f} Hz | RBs={len(self.rb_pubs)} | Skels={len(self.skel_pubs)}')

    def destroy_node(self):
        try:
            self.client.shutdown()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = NatNetROS2Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
