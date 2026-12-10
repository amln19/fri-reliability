#!/usr/bin/env python3
"""Capture map clicks for gate review. Subscribes only; never moves a car."""
import argparse
import json
import math
from pathlib import Path
import time
import rclpy
from geometry_msgs.msg import PointStamped


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--private-domain',type=int,required=True)
    ap.add_argument('--output',type=Path,default=Path('/logs/pass_gate_clicks.json'))
    ap.add_argument('--timeout',type=float,default=1800)
    a=ap.parse_args()
    if not 0<=a.private_domain<=232 or not 0<a.timeout<=1800:
        ap.error('invalid domain or timeout')
    rclpy.init(domain_id=a.private_domain)
    n=rclpy.create_node('pass_gate_point_capture',enable_rosout=False,start_parameter_services=False)
    points=[]

    def receive(m):
        if m.header.frame_id!='map' or not all(math.isfinite(v) for v in (m.point.x,m.point.y)):
            print('Ignored point: need finite map coordinates',flush=True)
            return
        points.append(dict(x=m.point.x,y=m.point.y,frame_id=m.header.frame_id,recorded_at_ns=time.time_ns()))
        a.output.write_text(json.dumps(dict(points=points,advisory_only=True,geometry_reviewed=False),indent=2)+'\n')
        print('Recorded point',len(points),points[-1],flush=True)

    n.create_subscription(PointStamped,'/clicked_point',receive,10)
    print('READY: use Publish Point twice in RViz. 1: upstream circulating lane. 2: downstream rear-clear location. No pose/goal changes.',flush=True)
    end=time.monotonic()+a.timeout
    try:
        while len(points)<2 and time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.1)
        print('Recorded',len(points),'points in',a.output,flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    main()
