"""Send one reviewed V2V merge to local Nav2. Preview is the default."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.msg import CollisionMonitorState, Costmap
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener

from replay_merge_trigger import MergeTrigger


def load_path(path):
    data = json.loads(path.read_text())
    poses = data.get('poses', []) if isinstance(data, dict) and data.get('frame_id') == 'map' else []
    if (not isinstance(poses, list) or len(poses) < 2
            or any(not isinstance(pose, list) or len(pose) != 3
                   or not all(type(v) in (int, float) and math.isfinite(v) for v in pose)
                   for pose in poses)):
        raise ValueError('path requires two or more finite [x, y, yaw_deg] poses in map')
    if any(not 0 < math.hypot(a[0]-b[0], a[1]-b[1]) <= .15 for a,b in zip(poses, poses[1:])):
        raise ValueError('path poses must be distinct and at most 0.15 m apart')
    return poses


def map_pose(point, stamp):
    x, y, heading_deg = point
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = stamp
    pose.pose.position.x = x
    pose.pose.position.y = y
    half_heading = math.radians(heading_deg)/2
    pose.pose.orientation.z = math.sin(half_heading)
    pose.pose.orientation.w = math.cos(half_heading)
    return pose


def path_obstruction(poses, costmap):
    metadata = costmap.metadata
    resolution = metadata.resolution
    width, height = metadata.size_x, metadata.size_y
    origin = metadata.origin
    if (costmap.header.frame_id != 'map' or resolution <= 0 or not width or not height
            or len(costmap.data) != width * height
            or any(abs(v) > 1e-6 for v in (
                origin.orientation.x, origin.orientation.y, origin.orientation.z))):
        return 'invalid map costmap'
    ox, oy = origin.position.x, origin.position.y
    cell_radius = resolution / math.sqrt(2)
    # Use the whole-car rectangle from roundabout_safety.yaml. Sample its
    # sweep between path poses and account for the unobserved half step.
    for (x, y, h), (nx, ny, nh) in zip(poses, poses[1:]):
        travel = math.hypot(nx-x, ny-y)
        turn = math.remainder(math.radians(nh-h), 2*math.pi)
        steps = max(1, math.ceil(travel/.012), math.ceil(abs(turn)/.04))
        margin = cell_radius + (travel/2 + .16*abs(turn))/steps
        radius = .32 + margin
        for step in range(steps+1):
            px, py = x+(nx-x)*step/steps, y+(ny-y)*step/steps
            angle = math.radians(h)+turn*step/steps
            c, s = math.cos(angle), math.sin(angle)
            left = math.floor((px-radius-ox)/resolution)
            right = math.floor((px+radius-ox)/resolution)
            bottom = math.floor((py-radius-oy)/resolution)
            top = math.floor((py+radius-oy)/resolution)
            if left < 0 or right >= width or bottom < 0 or top >= height:
                return f'outside the map near ({px:.2f}, {py:.2f})'
            for iy in range(bottom, top+1):
                dy = oy+(iy+.5)*resolution-py
                for ix in range(left, right+1):
                    if costmap.data[iy*width+ix] < 254:
                        continue
                    dx = ox+(ix+.5)*resolution-px
                    forward, lateral = dx*c + dy*s, -dx*s + dy*c
                    distance = math.hypot(max(-.20-forward, forward-.27, 0), max(abs(lateral)-.17, 0))
                    if distance <= margin:
                        return f'occupied or unknown near ({px:.2f}, {py:.2f})'
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--private-domain', type=int, default=14)
    destination = parser.add_mutually_exclusive_group(required=True)
    destination.add_argument('--goal', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    destination.add_argument('--path', type=Path, help='reviewed continuous merge and loop path')
    parser.add_argument('--controller-id', default='FollowPath',
                        help='Nav2 controller plugin to use for --path')
    parser.add_argument('--behavior-tree', default='',
                        help='absolute path to the merge tree in the Nav2 server container')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--solo-check', action='store_true',
                        help='execute one R1-triggered check while the peer car is parked clear')
    parser.add_argument('--start', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    parser.add_argument('--start-position-tolerance-m', type=float, default=.20)
    parser.add_argument('--start-heading-tolerance-deg', type=float, default=math.degrees(.35))
    parser.add_argument('--verified-gap-s', type=float,
                        help='conservative return gap from the first observed clearance')
    parser.add_argument('--merge-budget-s', type=float,
                        help='conservative merge duration including startup and rear clearance')
    args = parser.parse_args()
    if args.goal is not None and not all(map(math.isfinite, args.goal)):
        parser.error('goal coordinates and heading must be finite')
    if args.path is not None and (args.behavior_tree or args.start is not None):
        parser.error('--path supplies its own start and uses FollowPath directly')
    poses = None
    if args.path is not None:
        try:
            poses = load_path(args.path)
        except (ValueError, OSError, OverflowError) as exc:
            parser.error(str(exc))
        args.start = poses[0]
    if args.execute and (
        args.start is None or not all(map(math.isfinite, args.start))
        or not 0 < args.start_position_tolerance_m < math.inf
        or not 0 < args.start_heading_tolerance_deg <= 180
    ):
        parser.error('execution requires a reviewed start pose and valid tolerances')
    if args.solo_check and (not args.execute or not (args.behavior_tree or poses)):
        parser.error('a solo check requires --execute and a reviewed behavior tree or path')
    if args.execute and not args.solo_check and (
        args.verified_gap_s is None or args.merge_budget_s is None
        or not 0 < args.merge_budget_s < args.verified_gap_s < math.inf
    ):
        parser.error('a two-car trial requires a verified gap and merge budget')

    rclpy.init(domain_id=args.private_domain, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('v2v_merge_connector')
    action_type = FollowPath if poses else NavigateToPose
    action_topic = '/follow_path' if poses else '/navigate_to_pose'
    client = ActionClient(node, action_type, action_topic)
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    local = {}
    recent_odometry = deque(maxlen=6)

    def cache(name, message):
        local[name] = message, time.monotonic_ns()

    def fresh(name):
        item = local.get(name)
        return item[0] if item and time.monotonic_ns() - item[1] < 250_000_000 else None

    def cache_odometry(message):
        cache('odom', message)
        recent_odometry.append(message)

    def cache_costmap(message):
        age = node.get_clock().now().nanoseconds - Time.from_msg(message.header.stamp).nanoseconds
        if not 0 <= age < 2_000_000_000:
            return
        result = path_obstruction(poses, message)
        if 'path_status' not in local or local['path_status'] != result:
            print(f'Path blocked: {result}' if result else 'Continuous path is clear in the live costmap.',
                  flush=True)
        local['path_status'] = result
        local['path_checked_at'] = time.monotonic_ns()

    def held_enable():
        joy = fresh('joy')
        return (
            joy is not None and len(joy.buttons) > 7 and len(joy.axes) > 4
            and joy.buttons[5] == 1 and not joy.buttons[4] and not joy.buttons[7]
            and abs(joy.axes[0]) < .1 and abs(joy.axes[4]) < .1
        )

    def start_ready():
        odom = fresh('odom')
        if odom is None or not abs(odom.twist.twist.linear.x) < .03:
            return False
        if odom.header.frame_id != 'odom' or odom.child_frame_id != 'base_link':
            return False
        now = node.get_clock().now().nanoseconds
        for sample in reversed(recent_odometry):
            stamp = Time.from_msg(sample.header.stamp)
            if (not 0 <= now - stamp.nanoseconds < 250_000_000
                    or sample.header.frame_id != 'odom' or sample.child_frame_id != 'base_link'
                    or not abs(sample.twist.twist.linear.x) < .03):
                continue
            try:
                transform = buffer.lookup_transform('map', 'odom', stamp)
            except TransformException:
                continue
            pose = do_transform_pose(sample.pose.pose, transform)
            break
        else:
            return False
        x, y, heading_deg = args.start
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        heading_error = math.remainder(yaw-math.radians(heading_deg), 2*math.pi)
        return (math.hypot(x-pose.position.x, y-pose.position.y) <= args.start_position_tolerance_m
                and abs(heading_error) <= math.radians(args.start_heading_tolerance_deg))

    goal_handle = None
    finished = False
    cancel_requested = False
    dispatch_started = False
    goal_future = None
    drive_until_ns = None

    def cancellation_check():
        nonlocal cancel_requested
        if not dispatch_started or finished or cancel_requested:
            return
        stop_zone = local.get('collision_stop')
        gap_expired = drive_until_ns is not None and time.monotonic_ns() >= drive_until_ns
        if not stop_zone and not gap_expired and held_enable():
            return
        cancel_requested = True
        if goal_handle is not None:
            goal_handle.cancel_goal_async()
        if stop_zone:
            reason = f'Collision monitor stop in {stop_zone}'
        elif gap_expired:
            reason = 'Verified gap expired'
        else:
            reason = 'R1 released or input stale'
        print(f'{reason}. Cancelling merge goal.', flush=True)

    def collision_state(message):
        local['collision_stop'] = (
            message.polygon_name or 'unnamed zone'
        ) if message.action_type == CollisionMonitorState.STOP else None
        cancellation_check()

    def result_received(future):
        nonlocal finished
        finished = True
        print(f'Nav2 result status {future.result().status}. Trial complete.', flush=True)

    def goal_response(future):
        nonlocal goal_handle, finished
        goal_handle = future.result()
        if not goal_handle.accepted:
            finished = True
            print('Nav2 rejected the merge request. Trial ended.', flush=True)
            return
        if cancel_requested or not held_enable():
            goal_handle.cancel_goal_async()
        goal_handle.get_result_async().add_done_callback(result_received)

    def send_goal():
        nonlocal dispatch_started, goal_future
        if (not held_enable() or not start_ready() or any(active_goals.values())
                or local.get('collision_stop') or not client.server_is_ready()):
            print('Goal inhibited. Check R1, start pose, Nav2, and collision monitor.', flush=True)
            return
        if poses and (local.get('path_status') is not None
                      or time.monotonic_ns() - local.get('path_checked_at', 0) >= 2_000_000_000):
            print('Goal inhibited. The live costmap needs a recent clear path.', flush=True)
            return
        stamp = node.get_clock().now().to_msg()
        message = action_type.Goal()
        if poses:
            message.path.poses = [map_pose(pose, stamp) for pose in poses]
            message.path.header = message.path.poses[0].header
            message.controller_id = args.controller_id
            message.goal_checker_id = 'general_goal_checker'
            message.progress_checker_id = 'progress_checker'
        else:
            message.pose = map_pose(args.goal, stamp)
            message.behavior_tree = args.behavior_tree
        dispatch_started = True
        goal_future = client.send_goal_async(message)
        goal_future.add_done_callback(goal_response)
        print(f'Sent one {action_type.__name__} merge request.', flush=True)

    def request(event):
        nonlocal drive_until_ns
        if not args.execute:
            if poses:
                print(f'PREVIEW: one FollowPath request with {len(poses)} poses in map.', flush=True)
            else:
                print(f'PREVIEW: one NavigateToPose goal in map: {args.goal}', flush=True)
            return
        elapsed = event.get('elapsed_since_clear_rx_s')
        age_s = (time.monotonic_ns() - event['recorded_monotonic_ns']) / 1e9
        if (
            event.get('geometry_reviewed') is not True
            or not isinstance(elapsed, (float, int))
            or not 0 <= elapsed + age_s < args.verified_gap_s - args.merge_budget_s
        ):
            print('GO inhibited. Check the gate and remaining gap. Restart for another trial.', flush=True)
            return
        drive_until_ns = event['recorded_monotonic_ns'] + round((args.verified_gap_s - elapsed)*1e9)
        send_goal()

    solo_released = False

    def solo_start():
        nonlocal solo_released
        joy = fresh('joy')
        if dispatch_started or joy is None or len(joy.buttons) < 6:
            return
        if not joy.buttons[5]:
            solo_released = True
        elif solo_released:
            solo_released = False
            send_goal()

    trigger = MergeTrigger(request)

    def advice(message):
        try:
            event = json.loads(message.data)
            if isinstance(event, dict):
                trigger.observe(event, time.monotonic_ns())
        except ValueError:
            trigger.clearance = None

    if not args.solo_check:
        node.create_subscription(String, '/merge_advice', advice, 1)
    status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    if poses:
        node.create_subscription(Costmap, '/global_costmap/costmap_raw', cache_costmap, status_qos)
    active_goals = {}
    if args.execute:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Joy, '/joystick', lambda m: cache('joy', m), qos)
        node.create_subscription(Odometry, '/odom', cache_odometry, qos)
        node.create_subscription(CollisionMonitorState, '/collision_monitor_state', collision_state, qos)
        for topic in ('/navigate_to_pose', '/navigate_through_poses', '/follow_path'):
            node.create_subscription(
                GoalStatusArray, f'{topic}/_action/status',
                lambda m, name=topic: active_goals.update(
                    {name: any(item.status in (1, 2, 3) for item in m.status_list)}),
                status_qos)
        node.create_timer(.05, cancellation_check)
    if args.solo_check:
        node.create_timer(.05, solo_start)
        print('Solo check ready. Release R1, then press and hold R1 to start.', flush=True)
    else:
        print('Waiting for a fresh clearance then GO, one attempt per launch.', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if goal_future is not None and not finished:
            if not goal_future.done():
                cancel_requested = True
                rclpy.spin_until_future_complete(node, goal_future, timeout_sec=.5)
            if goal_handle is not None and goal_handle.accepted and not finished:
                pending = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, pending, timeout_sec=.5)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
