#!/usr/bin/env python3
"""Advisory-only pass baseline. Publishes status, never goals/drive commands."""
import argparse
from dataclasses import fields
import json
import math
from pathlib import Path
import time
import uuid

import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from pass_gate import LoopRoute,GateConfig,PassDetector
from state import decode


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--private-domain',type=int,required=True)
    ap.add_argument('--config',type=Path,required=True)
    ap.add_argument('--vehicle',help='expected peer vehicle (overrides config)')
    ap.add_argument('--fixed-margin-s',type=float,
                    help='fixed advisory wait after the clear-state message is received')
    ap.add_argument('--topic',default='/v2v/peer_state')
    ap.add_argument('--clocks-synced',action='store_true')
    ap.add_argument('--local-pose-stale-s',type=float,default=.5)
    ap.add_argument('--log',type=Path)
    a=ap.parse_args()
    if not 0<=a.private_domain<=232:
        ap.error('invalid ROS domain')
    if not math.isfinite(a.local_pose_stale_s) or a.local_pose_stale_s<=0:
        ap.error('--local-pose-stale-s must be finite and positive')
    config=json.loads(a.config.read_text())
    route_path=a.config.parent/config['route_file']
    route=LoopRoute(json.loads(route_path.read_text())['points'])
    options={f.name:config[f.name] for f in fields(GateConfig) if f.name in config}
    if a.vehicle:
        options['vehicle_id']=a.vehicle
    if a.fixed_margin_s is not None:
        if not math.isfinite(a.fixed_margin_s) or a.fixed_margin_s<=0:
            ap.error('--fixed-margin-s must be finite and positive')
        options['clear_delay_s']=a.fixed_margin_s
    for point,key in [('approach_xy','approach_s'),('clear_xy','clear_s')]:
        distance,s,_,_=route.project(*config[point])
        if distance>config['corridor_half_width_m']:
            ap.error(point+' is too far from the recorded route')
        options[key]=s
    gate=GateConfig(**options)
    detector=PassDetector(route,gate,a.clocks_synced)
    rclpy.init(domain_id=a.private_domain)
    n=rclpy.create_node('pass_then_go_advisor',enable_rosout=False,start_parameter_services=False)
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    # Status consumers commonly request reliable QoS. State input remains
    # best effort; advice is local, reliable, and diagnostic only.
    pub=n.create_publisher(String,'/merge_advice',10)
    log=a.log.open('a',buffering=1) if a.log else None
    run_id=uuid.uuid4().hex
    local_pose={}
    previous_signature=(detector.phase,detector.reason,'WAIT')
    clear_pose_age_ms=None

    def local_pose_received(message):
        pose=message.pose.pose
        if not math.isfinite(pose.position.x) or not math.isfinite(pose.position.y):
            raise ValueError('received non-finite local AMCL position')
        local_pose.update(frame_id=message.header.frame_id,
                          stamp_ns=message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec,
                          x=pose.position.x,y=pose.position.y,
                          received_at_ns=time.time_ns(),
                          received_monotonic_ns=time.monotonic_ns())

    def log_event(event,result,wall_ns=None,mono_ns=None,state=None,extra=None):
        if not log:
            return None
        wall_ns=time.time_ns() if wall_ns is None else wall_ns
        mono_ns=time.monotonic_ns() if mono_ns is None else mono_ns
        row=dict(event=event,run_id=run_id,recorded_at_ns=wall_ns,
                 recorded_monotonic_ns=mono_ns,vehicle_id=gate.vehicle_id,
                 map_id=gate.map_id,route_id=gate.route_id,
                 fixed_wait_s=gate.clear_delay_s,go_window_s=gate.go_window_s,
                 clocks_synced=a.clocks_synced,
                 geometry_reviewed=config.get('geometry_reviewed') is True,
                 decision=result['decision'],phase=result['phase'],
                 reason=result['reason'],advisory_only=True)
        if detector.cleared_at is not None:
            row['elapsed_since_clear_rx_s']=max(0.,mono_ns/1e9-detector.cleared_at)
        if state is not None:
            row['state']=state
            row['message_age_ms']=(wall_ns-state['generated_at_ns'])/1e6
            row['peer_pose_age_ms']=(wall_ns-state['pose_at_ns'])/1e6
            row['velocity_age_ms']=(wall_ns-state['velocity_at_ns'])/1e6
        if local_pose:
            local=dict(local_pose)
            local['receive_age_ms']=(mono_ns-local['received_monotonic_ns'])/1e6
            local['pose_age_ms']=(wall_ns-local['stamp_ns'])/1e6
            row['local_pose']=local
            if (state is not None and state['frame_id']=='map' and
                    local['frame_id']=='map' and state['map_id']==gate.map_id):
                row['separation_map_estimate_m']=math.hypot(
                    state['x']-local['x'],state['y']-local['y'])
                row['separation_fresh']=(
                    a.clocks_synced and
                    0<=local['receive_age_ms']<=a.local_pose_stale_s*1000 and
                    0<=local['pose_age_ms']<=a.local_pose_stale_s*1000 and
                    0<=row['peer_pose_age_ms']<=gate.stale_s*1000)
        if extra:
            row.update(extra)
        log.write(json.dumps(row,allow_nan=False)+'\n')
        return row

    def log_transition(result,wall_ns=None,mono_ns=None,state=None):
        nonlocal previous_signature,clear_pose_age_ms
        signature=(result['phase'],result['reason'],result['decision'])
        if signature!=previous_signature:
            wall_ns=time.time_ns() if wall_ns is None else wall_ns
            mono_ns=time.monotonic_ns() if mono_ns is None else mono_ns
            extra={}
            if result['phase']=='CLEARING' and state is not None:
                clear_pose_age_ms=(wall_ns-state['pose_at_ns'])/1e6
                extra['clear_state_sequence']=state['sequence']
                extra['clear_state_pose_at_ns']=state['pose_at_ns']
                extra['clear_state_pose_age_ms']=clear_pose_age_ms
            elif result['phase']=='GO' and clear_pose_age_ms is not None:
                elapsed=max(0.,mono_ns/1e9-detector.cleared_at)
                extra['clear_state_pose_age_ms']=clear_pose_age_ms
                extra['clear_measurement_to_go_s']=(
                    clear_pose_age_ms/1000+elapsed if clear_pose_age_ms>=0 else None)
            log_event('phase_transition',result,wall_ns,mono_ns,state,extra)
            previous_signature=signature

    def receive(message):
        try:
            m=decode(message.data,gate.vehicle_id,gate.map_id)
        except (ValueError,TypeError,KeyError):
            detector.reset('invalid peer state')
            log_transition(detector.decision(time.monotonic(),time.time_ns()))
            return
        now=time.monotonic()
        wall_ns=time.time_ns()
        result=detector.observe(m,now,wall_ns)
        log_event('peer_state',result,wall_ns,time.monotonic_ns(),m)
        log_transition(result,wall_ns,time.monotonic_ns(),m)

    def tick():
        mono_ns = time.monotonic_ns()
        wall_ns = time.time_ns()
        result = detector.decision(mono_ns / 1e9, wall_ns)
        result.update(recorded_at_ns=wall_ns, recorded_monotonic_ns=mono_ns,
                      vehicle_id=gate.vehicle_id, map_id=gate.map_id, run_id=run_id,
                      clocks_synced=a.clocks_synced, fixed_wait_s=gate.clear_delay_s,
                      go_window_s=gate.go_window_s,
                      geometry_reviewed=config.get('geometry_reviewed') is True)
        if detector.cleared_at is not None:
            result['elapsed_since_clear_rx_s'] = max(0., mono_ns / 1e9 - detector.cleared_at)
        pub.publish(String(data=json.dumps(result)))
        log_transition(result,result['recorded_at_ns'],time.monotonic_ns())
        # Print transitions, including brief GO windows, rather than sampling
        # once per second and potentially hiding the entire GO event.
        signature=(result['decision'],result['phase'],result['reason'])
        if signature!=tick.previous:
            print(f"{result['decision']} [{result['phase']}] {result['reason']} | ADVISORY ONLY",flush=True)
            tick.previous=signature

    tick.previous=None
    n.create_subscription(String,a.topic,receive,qos)
    pose_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',local_pose_received,pose_qos)
    n.create_timer(.05,tick)
    log_event('run_start',detector.decision(time.monotonic(),time.time_ns()))
    print(f'Pass-only advisor: gate span {detector.span:.3f}m, fixed wait {gate.clear_delay_s:.2f}s; no actuation',flush=True)
    if config.get('geometry_reviewed') is not True:
        print('CANDIDATE GEOMETRY: physical whole-car clearance is unverified. GO is for shadow observation only.',flush=True)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if log:log.close()
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    main()
