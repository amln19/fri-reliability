"""Hardware-free ROS pass-advisor smoke test, isolated test domain 75 only."""
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from std_msgs.msg import String
from test_state import sample


def main():
    rclpy.init(domain_id=75)
    n=rclpy.create_node('pass_advisor_test',enable_rosout=False,start_parameter_services=False)
    pub=n.create_publisher(String,'/v2v/peer_state',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    pose_pub=n.create_publisher(PoseWithCovarianceStamped,'/amcl_pose',
        QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    advice=[]
    n.create_subscription(String,'/merge_advice',lambda m:advice.append(json.loads(m.data)),10)
    child=None
    try:
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)
            (folder/'loop.json').write_text(json.dumps({'points':[(0,0),(4,0),(4,4),(0,4)]}))
            config=dict(route_file='loop.json',approach_xy=[1,0],clear_xy=[1.5,0],
                        corridor_half_width_m=.3,map_id='test-map',route_id='loop',vehicle_id='utav14')
            (folder/'gate.json').write_text(json.dumps(config))
            log=folder/'advice.jsonl'
            child=subprocess.Popen([sys.executable,'-u',str(Path(__file__).with_name('pass_advisor.py')),
                                    '--private-domain','75','--config',str(folder/'gate.json'),
                                    '--vehicle','utav04','--fixed-margin-s','.15','--clocks-synced',
                                    '--log',str(log)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
            end=time.monotonic()+15
            while pub.get_subscription_count()<1 and time.monotonic()<end:
                rclpy.spin_once(n,timeout_sec=.05)
            assert pub.get_subscription_count()>0,'advisor did not subscribe'
            for i in range(56):
                pose=PoseWithCovarianceStamped()
                pose.header.frame_id='map'
                now=time.time_ns()
                pose.header.stamp.sec,pose.header.stamp.nanosec=divmod(now,1_000_000_000)
                pose.pose.pose.position.x=0.
                pose.pose.pose.position.y=0.
                pose_pub.publish(pose)
                deadline=time.monotonic()+.03
                while time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.005)
                now=time.time_ns()
                m=sample(vehicle_id='utav04',route_id='loop',generated_at_ns=now,
                         pose_at_ns=now,velocity_at_ns=now,sequence=i,x=.8+i*.02,y=0.,yaw=0.,speed_mps=.2)
                pub.publish(String(data=json.dumps(m)))
                deadline=time.monotonic()+.1
                while time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.005)
            assert any(m['decision']=='GO' for m in advice),'observed pass never yielded GO'
            assert advice[-1]['decision']=='WAIT','GO window did not expire'
            assert all(m['advisory_only'] for m in advice)
            topics={name for name,_ in n.get_topic_names_and_types()}
            assert not topics.intersection({'/cmd_vel','/vesc_drive','/ackermann_curvature_drive','/goal_pose','/initialpose','/tf'})
            print('PASS: fixed-margin advice changes WAIT -> GO -> WAIT, advisory-only; no command topics')
    finally:
        if child:
            child.send_signal(signal.SIGINT)
            try:out,_=child.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill();out,_=child.communicate()
            if child.returncode not in (0,-signal.SIGINT):print(out)
            if log.exists():
                records=[json.loads(line) for line in log.read_text().splitlines()]
                transitions=[r for r in records if r.get('event')=='phase_transition']
                go=next(r for r in transitions if r.get('phase')=='GO')
                assert next(r for r in records if r.get('event')=='run_start')['fixed_wait_s']==.15
                assert .14<=go['elapsed_since_clear_rx_s']<.5
                assert any(r.get('event')=='peer_state' and r.get('state',{}).get('vehicle_id')=='utav04'
                           for r in records)
                assert any(r.get('event')=='peer_state' and r.get('separation_fresh') is True
                           for r in records)
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    main()
