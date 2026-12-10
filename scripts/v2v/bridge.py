#!/usr/bin/env python3
"""State-only ROS domain bridge. Never publishes goals, TF, or driving commands."""
import argparse
import json
import math
import random
import time
import uuid

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_pose
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from state import Order, decode, fixed_margin_timing, health

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST, depth=1)
POSE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      history=HistoryPolicy.KEEP_LAST, depth=1)


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw_from_quaternion(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y),
                      1-2*(q.y*q.y + q.z*q.z))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('mode', choices=['tx', 'rx', 'monitor'])
    ap.add_argument('--private-domain', type=int, required=True,
                    help='domain of the car running this process (14 on utav14, 15 on utav04)')
    ap.add_argument('--shared-domain', type=int, default=50)
    ap.add_argument('--vehicle', required=True, help='identity of the circulating car, on BOTH ends')
    ap.add_argument('--map-id', required=True, help='same verified map identifier on both cars')
    ap.add_argument('--route-id', default='roundabout_lap')
    ap.add_argument('--rate', type=float,
                    help='legacy fixed transmit rate; overrides the randomized interval range')
    ap.add_argument('--publish-interval-min-ms', type=float, default=100.0)
    ap.add_argument('--publish-interval-max-ms', type=float, default=300.0)
    ap.add_argument('--simulated-latency-min-ms', type=float, default=0.0)
    ap.add_argument('--simulated-latency-max-ms', type=float, default=300.0)
    ap.add_argument('--fixed-margin-s', type=float, default=0.3,
                    help='shadow-only fixed wait recorded by the receiver')
    ap.add_argument('--stale', type=float, default=0.5)
    ap.add_argument('--clocks-synced', action='store_true', help='only after verifying both clocks')
    ap.add_argument('--log', help='append JSONL: raw state plus receiver observation times')
    a = ap.parse_args()
    if not a.vehicle.replace('_', '').isalnum():
        ap.error('vehicle must contain only letters, digits, or underscores')
    if not (0 <= a.private_domain <= 232 and 0 <= a.shared_domain <= 232):
        ap.error('domain must be between 0 and 232')
    if a.private_domain == a.shared_domain:
        ap.error('private and shared domains must differ')
    if a.rate is not None and (not math.isfinite(a.rate) or not 0 < a.rate <= 50):
        ap.error('rate must be greater than 0 and at most 50')
    if (not math.isfinite(a.publish_interval_min_ms) or
            not math.isfinite(a.publish_interval_max_ms) or
            a.publish_interval_min_ms < 10 or
            a.publish_interval_max_ms < a.publish_interval_min_ms or
            a.publish_interval_max_ms > 60_000):
        ap.error('publish intervals must satisfy 10 <= min <= max <= 60000 ms')
    if (not math.isfinite(a.simulated_latency_min_ms) or
            not math.isfinite(a.simulated_latency_max_ms) or
            a.simulated_latency_min_ms < 0 or
            a.simulated_latency_max_ms < a.simulated_latency_min_ms or
            a.simulated_latency_max_ms > 60_000):
        ap.error('simulated latency must satisfy 0 <= min <= max <= 60000 ms')
    if not (math.isfinite(a.fixed_margin_s) and 0 <= a.fixed_margin_s <= 3600):
        ap.error('fixed margin must be between 0 and 3600 seconds')
    if not (math.isfinite(a.stale) and a.stale > 0):
        ap.error('stale limit must be finite and greater than 0')
    if a.rate is not None:
        interval = 1000.0 / a.rate
        interval_min_ms = interval_max_ms = interval
    else:
        interval_min_ms = a.publish_interval_min_ms
        interval_max_ms = a.publish_interval_max_ms
    contexts, nodes, executors = [], [], []
    log = open(a.log, 'a', buffering=1) if a.log else None

    def node(domain, name):
        ctx = Context()
        rclpy.init(context=ctx, domain_id=domain)
        contexts.append(ctx)
        n = Node(name, context=ctx, enable_rosout=False,
                 start_parameter_services=False, enable_logger_service=False)
        nodes.append(n)
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(n)
        executors.append(ex)
        return n

    last, counters = {}, {'received': 0, 'rejected': 0}
    ordering = Order()
    wire_topic, local_topic = f'/fleet/{a.vehicle}/state', '/v2v/peer_state'
    try:
        if a.mode == 'tx':
            source = node(a.private_domain, 'v2v_state_source')
            dest = node(a.shared_domain, 'v2v_state_sender')
            pub = dest.create_publisher(String, wire_topic, QOS)
            source.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                       lambda m: last.update(pose=m), POSE_QOS)
            source.create_subscription(Odometry, '/odom', lambda m: last.update(odom=m), QOS)
            tf_buffer = Buffer(node=source)
            tf_listener = TransformListener(tf_buffer, source)
            session, sequence = uuid.uuid4().hex, 0
            next_send_at = 0.0

            def tick():
                nonlocal sequence, next_send_at
                now = time.monotonic()
                if now < next_send_at:
                    return
                if 'odom' not in last:
                    return
                p, o = last.get('pose'), last['odom']
                if o.header.frame_id != 'odom' or o.child_frame_id != 'base_link':
                    last['waiting'] = 'need odometry in odom/base_link frames'
                    return
                # Pose and speed must refer to the SAME odometry sample.
                # Apply only map->odom TF at that sample time; do not wait
                # for a duplicate odom->base_link TF or re-date raw AMCL.
                try:
                    correction = tf_buffer.lookup_transform('map', 'odom', Time.from_msg(o.header.stamp))
                    position = do_transform_pose(o.pose.pose, correction)
                except (TransformException, ValueError) as e:
                    last['waiting'] = 'waiting for map->odom at odometry time: ' + str(e)[:140]
                    return
                q = position.orientation
                norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
                if not math.isfinite(norm) or abs(norm - 1.0) > 0.05:
                    last['waiting'] = 'invalid odometry/map orientation'
                    return
                generated_at_ns = source.get_clock().now().nanoseconds
                latency_min_ns = round(a.simulated_latency_min_ms * 1_000_000)
                latency_max_ns = round(a.simulated_latency_max_ms * 1_000_000)
                simulated_latency_ns = random.randint(latency_min_ns, latency_max_ns)
                m = dict(schema_version=1, vehicle_id=a.vehicle, session_id=session,
                         sequence=sequence, generated_at_ns=generated_at_ns,
                         simulated_latency_ns=simulated_latency_ns,
                         simulated_arrival_at_ns=generated_at_ns + simulated_latency_ns,
                         pose_at_ns=stamp_ns(o.header.stamp), velocity_at_ns=stamp_ns(o.header.stamp),
                         localization_at_ns=stamp_ns(p.header.stamp) if p is not None else None,
                         pose_source='map_correction_composed_with_odometry',
                         frame_id=correction.header.frame_id, map_id=a.map_id, route_id=a.route_id,
                         velocity_frame=o.child_frame_id,
                         x=position.position.x, y=position.position.y,
                         yaw=yaw_from_quaternion(q),
                         speed_mps=o.twist.twist.linear.x)
                try:
                    raw = json.dumps(m, allow_nan=False, separators=(',', ':'))
                    decode(raw, a.vehicle, a.map_id)
                except (ValueError, TypeError) as e:
                    counters['rejected'] += 1
                    last['waiting'] = str(e)
                    return
                pub.publish(String(data=raw))
                sequence += 1
                counters['received'] += 1
                last['sent'] = now
                last['waiting'] = ''
                next_send_at = now + random.uniform(interval_min_ms, interval_max_ms) / 1000.0

            source.create_timer(min(0.01, interval_min_ms / 1000.0), tick)
        else:
            source = node(a.shared_domain if a.mode == 'rx' else a.private_domain,
                          'v2v_state_receiver' if a.mode == 'rx' else 'v2v_state_monitor')
            pub = None
            if a.mode == 'rx':
                dest = node(a.private_domain, 'v2v_state_local')
                pub = dest.create_publisher(String, local_topic, QOS)
                dest.create_subscription(
                    PoseWithCovarianceStamped, '/amcl_pose',
                    lambda m: last.update(receiver_pose=m), POSE_QOS)
                dest.create_subscription(
                    Odometry, '/odom', lambda m: last.update(receiver_odom=m), QOS)

            def receive(msg):
                try:
                    m = decode(msg.data, a.vehicle, a.map_id)
                    if not ordering.accept(m):
                        raise ValueError('duplicate or out-of-order state')
                except (ValueError, TypeError, KeyError):
                    counters['rejected'] += 1
                    return
                last.update(state=m, rx=time.monotonic())
                counters['received'] += 1
                if log:
                    received_at_ns = time.time_ns()
                    received_monotonic_ns = time.monotonic_ns()
                    receiver_pose = last.get('receiver_pose')
                    receiver_odom = last.get('receiver_odom')
                    receiver_state = None
                    distance = None
                    if receiver_pose is not None:
                        rp = receiver_pose.pose.pose
                        receiver_state = dict(
                            frame_id=receiver_pose.header.frame_id,
                            pose_at_ns=stamp_ns(receiver_pose.header.stamp),
                            x=rp.position.x, y=rp.position.y,
                            yaw=yaw_from_quaternion(rp.orientation))
                        if receiver_pose.header.frame_id == m['frame_id'] == 'map':
                            distance = math.hypot(m['x'] - rp.position.x,
                                                  m['y'] - rp.position.y)
                    if receiver_odom is not None:
                        if receiver_state is None:
                            receiver_state = {}
                        receiver_state.update(
                            velocity_at_ns=stamp_ns(receiver_odom.header.stamp),
                            speed_mps=receiver_odom.twist.twist.linear.x,
                            velocity_frame=receiver_odom.child_frame_id)
                    baseline = fixed_margin_timing(m, a.fixed_margin_s)
                    if baseline is not None:
                        baseline['simulated_deadline_at_sender_ns'] = baseline.pop(
                            'hypothetical_due_at_ns')
                        baseline['receiver_received_at_ns'] = received_at_ns
                        baseline['receiver_hypothetical_due_at_ns'] = (
                            received_at_ns + baseline['fixed_margin_ns'])
                    log.write(json.dumps(dict(received_at_ns=received_at_ns,
                                              received_monotonic_ns=received_monotonic_ns,
                                              receiver_state=receiver_state,
                                              inter_vehicle_distance_m=distance,
                                              fixed_margin_baseline=baseline,
                                              state=m))+'\n')
                if pub is not None:
                    pub.publish(msg)

            source.create_subscription(String, wire_topic if a.mode == 'rx' else local_topic, receive, QOS)

        print(f'{a.mode}: private={a.private_domain} shared={a.shared_domain}; state only; Ctrl+C stops', flush=True)
        last_print = 0
        while all(ctx.ok() for ctx in contexts):
            for index, ex in enumerate(executors):
                # Avoid adding an idle output-context wait to every source
                # callback; TF plus odometry can exceed 50 callbacks/second.
                ex.spin_once(timeout_sec=0.005 if index == 0 else 0.0)
            now = time.monotonic()
            if now-last_print >= 1:
                last_print = now
                m = last.get('state')
                if a.mode == 'tx':
                    status = ('transmitting source states' if now-last.get('sent',-1e10)<a.stale
                              else 'waiting for valid odometry and map transform')
                    detail = f" pose_seen={'pose' in last} odom_seen={'odom' in last}"
                    if last.get('waiting'):
                        detail += ' reason=' + last['waiting']
                else:
                    status = health(m, time.time_ns(), now-last.get('rx', now), a.clocks_synced, a.stale)
                    detail = '' if m is None else f" seq={m['sequence']} x={m['x']:.3f} y={m['y']:.3f} v={m['speed_mps']:.3f}"
                    if m and m.get('simulated_latency_ns') is not None:
                        baseline = fixed_margin_timing(m, a.fixed_margin_s)
                        detail += (f" simulated_latency_ms={m['simulated_latency_ns']/1e6:.0f}"
                                   f" baseline_pose_to_due_ms={baseline['pose_measurement_to_due_ns']/1e6:.0f}")
                    if m and a.clocks_synced:
                        detail += ' age_ms=' + '/'.join(f'{(time.time_ns()-m[k])/1e6:.0f}' for k in
                                                       ('generated_at_ns', 'pose_at_ns', 'velocity_at_ns'))
                print(f'{status}{detail} count={counters["received"]} rejected={counters["rejected"]}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        for ex in executors:
            ex.shutdown()
        for n in nodes:
            n.destroy_node()
        for ctx in contexts:
            if ctx.ok():
                ctx.shutdown()
        if log:
            log.close()


if __name__ == '__main__':
    main()
