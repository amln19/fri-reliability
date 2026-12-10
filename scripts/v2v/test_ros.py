"""End-to-end test. Run ONLY in an isolated, hardware-free Docker container.

Uses test domains 71/72/73, never the cars' production domains.
"""
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import TransformBroadcaster
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from state import health


def main():
    contexts, nodes, executors, children = [], [], [], []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

    def make(domain, name):
        ctx = Context()
        rclpy.init(context=ctx, domain_id=domain)
        n = Node(name, context=ctx, enable_rosout=False, start_parameter_services=False)
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(n)
        contexts.append(ctx)
        nodes.append(n)
        executors.append(ex)
        return n

    def pump(seconds, publish=True, publish_pose=True, publish_transform=True):
        end = time.monotonic()+seconds
        next_publish = 0.
        while time.monotonic() < end:
            if publish and time.monotonic()>=next_publish:
                next_publish=time.monotonic()+.05
                stamp = source.get_clock().now().to_msg()
                odom.header.stamp = stamp
                odom.pose.pose.position.y=-(pose.pose.pose.position.x-.25)
                if publish_transform:
                    future=source.get_clock().now().nanoseconds+100_000_000
                    correction.header.stamp.sec,correction.header.stamp.nanosec=divmod(future,1_000_000_000)
                    tf_pub.sendTransform(correction)
                if publish_pose:
                    pose.header.stamp = stamp
                    pose_pub.publish(pose)
                odom_pub.publish(odom)
            for ex in executors:
                ex.spin_once(timeout_sec=.002)

    try:
        source = make(71, 'synthetic_state_source')
        sink = make(73, 'test_state_sink')
        pose_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        pose_pub = source.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', pose_qos)
        receiver_pose_pub = sink.create_publisher(
            PoseWithCovarianceStamped, '/amcl_pose', pose_qos)
        odom_pub = source.create_publisher(Odometry, '/odom', qos)
        tf_pub=TransformBroadcaster(source)
        correction=TransformStamped()
        correction.header.frame_id='map'
        correction.child_frame_id='odom'
        correction.transform.translation.x=.25
        correction.transform.rotation.z=math.sin(math.pi/4)
        correction.transform.rotation.w=math.cos(math.pi/4)
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = 1.25
        pose.pose.pose.orientation.w = 1.0
        pose.header.stamp = source.get_clock().now().to_msg()
        pose_pub.publish(pose)
        receiver_pose = PoseWithCovarianceStamped()
        receiver_pose.header.frame_id = 'map'
        receiver_pose.header.stamp = sink.get_clock().now().to_msg()
        receiver_pose.pose.pose.orientation.w = 1.0
        receiver_pose_pub.publish(receiver_pose)
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.
        odom.twist.twist.linear.x = .35
        received = []
        receiver_log = Path('/tmp/v2v_received.jsonl')
        sink.create_subscription(String, '/v2v/peer_state', lambda m: received.append(json.loads(m.data)), qos)
        for mode, private in [('tx', '71'), ('rx', '73')]:
            command = [sys.executable, '-u', str(Path(__file__).with_name('bridge.py')),
                       mode, '--private-domain', private, '--shared-domain', '72',
                       '--vehicle', 'utav04', '--map-id', 'synthetic-only', '--clocks-synced']
            if mode == 'rx':
                command.extend(['--log', str(receiver_log)])
            children.append(subprocess.Popen(command,
                                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True))
        deadline = time.monotonic()+25
        while len(received) < 5 and time.monotonic() < deadline:
            pump(.25, publish_pose=False)
        assert len(received) >= 5, 'No end-to-end state stream'
        m = received[-1]
        assert abs(m['x']-1.25)<1e-6 and m['speed_mps'] == .35, m
        assert abs(m['yaw']-math.pi/2)<1e-6, 'Pose was not rotated into map frame'
        assert m['pose_at_ns']==m['velocity_at_ns']
        assert m['pose_source']=='map_correction_composed_with_odometry'
        assert 'FRESH STATE' in health(m,time.time_ns(),0,True,.5), 'Current odometry was hidden by old AMCL'
        assert 0 <= m['simulated_latency_ns'] <= 300_000_000, m
        assert m['simulated_arrival_at_ns'] == m['generated_at_ns'] + m['simulated_latency_ns'], m
        log_rows = [json.loads(line) for line in receiver_log.read_text().splitlines()]
        assert log_rows, 'Receiver did not write state log'
        baseline = log_rows[-1]['fixed_margin_baseline']
        assert baseline['simulated_deadline_at_sender_ns'] == log_rows[-1]['state']['simulated_arrival_at_ns'] + 300_000_000
        assert baseline['receiver_hypothetical_due_at_ns'] == (
            baseline['receiver_received_at_ns'] + 300_000_000)
        assert abs(log_rows[-1]['inter_vehicle_distance_m'] - 1.25) < 1e-6
        report_dir = Path('/tmp/v2v_report')
        subprocess.run([sys.executable, str(Path(__file__).with_name('analyze_v2v.py')),
                        str(receiver_log), '--output-dir', str(report_dir)],
                       check=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        report = json.loads((report_dir / 'summary.json').read_text())
        assert report['sample_count'] >= 5
        assert all((report_dir / name).is_file()
                   for name in ('samples.csv', 'simulated_latency.svg',
                                'fixed_margin.svg', 'trajectory.svg',
                                'inter_vehicle_distance.svg'))
        latched_pose_at = pose.header.stamp.sec*1_000_000_000+pose.header.stamp.nanosec
        deadline = time.monotonic()+5
        while (received[-1]['localization_at_ns'] is None or received[-1]['localization_at_ns'] <= latched_pose_at) and time.monotonic() < deadline:
            pose.header.stamp = source.get_clock().now().to_msg()
            pose_pub.publish(pose)
            pump(.1, publish_pose=False)
        assert received[-1]['localization_at_ns'] is not None and received[-1]['localization_at_ns'] > latched_pose_at, 'Original AMCL metadata did not propagate'
        m = received[-1]
        assert 'FRESH STATE' in health(m, time.time_ns(), 0, True, .5)
        first_x = m['x']
        pose.pose.pose.position.x = 2.5
        pose.header.stamp = source.get_clock().now().to_msg()
        pose_pub.publish(pose)
        deadline = time.monotonic()+5
        while abs(received[-1]['x']-first_x)<1e-6 and time.monotonic() < deadline:
            pump(.25, publish_pose=False)
        assert abs(received[-1]['x']-2.5)<1e-6, 'Changed odometry position did not propagate'
        frozen_stamp=received[-1]['localization_at_ns']
        pump(.8,publish_pose=False)
        assert received[-1]['localization_at_ns']==frozen_stamp, 'AMCL measurement was re-dated'
        assert 'FRESH STATE' in health(received[-1],time.time_ns(),0,True,.5)
        pump(1., publish=False)
        assert health(received[-1], time.time_ns(), 0, True, .5) == 'STATE STALE', 'Stopped odometry was treated as fresh'
        pump(.6,publish_pose=False,publish_transform=False)
        before=len(received)
        pump(.5,publish_pose=False,publish_transform=False)
        assert len(received)==before, 'Transmitted without a matching map correction'
        # The actual graph must expose no command publishers from this pipeline.
        topics = {name for name, _ in sink.get_topic_names_and_types()}
        assert not topics.intersection({'/cmd_vel', '/vesc_drive', '/ackermann_curvature_drive', '/goal_pose', '/tf'}), topics
        print(f'PASS: {len(received)} end-to-end states; current map pose and original AMCL time separated; old odometry/missing TF rejected as usable; teammate timing/logging/analysis preserved; no command topics')
    finally:
        for child in children:
            child.send_signal(signal.SIGINT)
        for child in children:
            try:
                output, _ = child.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                output, _ = child.communicate()
            if child.returncode not in (0, -signal.SIGINT):
                print(output)
                raise RuntimeError(f'bridge exit {child.returncode}')
        for ex in executors:
            ex.shutdown()
        for n in nodes:
            n.destroy_node()
        for ctx in contexts:
            ctx.shutdown()


if __name__ == '__main__':
    main()
