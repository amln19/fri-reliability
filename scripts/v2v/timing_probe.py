#!/usr/bin/env python3
"""Timestamp-only diagnostic. Does not adjust clocks or interact with ROS/control.

Uses the four-timestamp offset/delay equations in RFC 5905 section 8.
Application timestamps include scheduling delay; this is not hardware PTP.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import secrets
import socket
import statistics
import time


def estimate(t1, t2, t3, t4, elapsed_ns):
    processing = t3-t2
    if processing < 0 or abs((t4-t1)-elapsed_ns) > 5_000_000:
        raise ValueError('clock stepped during exchange')
    rtt = elapsed_ns-processing
    if rtt < 0:
        raise ValueError('invalid timing sample')
    return dict(rtt_ms=rtt/1e6, server_minus_client_ms=((t2-t1)+(t3-t4))/2e6,
                lower_ms=(t3-t4)/1e6, upper_ms=(t2-t1)/1e6)


def distribution(values):
    if not values:
        return None
    values = sorted(values)
    return dict(min=round(values[0],3), median=round(statistics.median(values),3),
                p95=round(values[math.ceil(.95*len(values))-1],3), max=round(values[-1],3))


def stream_summary(path, start, end):
    if not path.exists():
        return {'error': 'receiver log not found', 'path': str(path)}
    # Bound memory even if an experiment has been logging for hours.
    with path.open() as f:
        tail = deque(f, maxlen=12000)
    rows = []
    for raw in tail:
        try:
            row = json.loads(raw)
            if start <= row['received_monotonic_ns'] <= end:
                rows.append(row)
        except (ValueError, KeyError, TypeError):
            continue
    if len(rows)<2:
        return {'samples': len(rows), 'note': 'leave the receiver running during this check'}
    gaps = [(b['received_monotonic_ns']-a['received_monotonic_ns'])/1e6
            for a,b in zip(rows,rows[1:])]
    packet_age = [(r['received_at_ns']-r['state']['generated_at_ns'])/1e6 for r in rows]
    source_age = [(r['state']['generated_at_ns']-r['state']['pose_at_ns'])/1e6 for r in rows]
    missing = sum(max(0,b['state']['sequence']-a['state']['sequence']-1)
                  for a,b in zip(rows,rows[1:])
                  if a['state']['session_id']==b['state']['session_id'])
    elapsed = (rows[-1]['received_monotonic_ns']-rows[0]['received_monotonic_ns'])/1e9
    return dict(samples=len(rows), receive_hz=round((len(rows)-1)/elapsed,3),
                receive_gap_ms=distribution(gaps), sequence_gaps=missing,
                apparent_packet_age_at_receipt_ms=distribution(packet_age),
                position_age_at_transmission_ms=distribution(source_age))


def serve(a):
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((a.bind,a.port))
        sock.settimeout(1)
        deadline=time.monotonic()+a.seconds
        print(f'Timestamp-only server on {a.bind}:{a.port}; expires in {a.seconds:g}s',flush=True)
        count=0
        try:
            while time.monotonic()<deadline:
                try:
                    raw,peer=sock.recvfrom(513)
                    t2=time.time_ns()
                except socket.timeout:
                    continue
                if peer[0] not in a.allow_peer or len(raw)>512:
                    continue
                try:
                    m=json.loads(raw)
                    if not isinstance(m.get('nonce'),str) or len(m['nonce'])!=32 or type(m.get('t1')) is not int:
                        continue
                    reply=dict(nonce=m['nonce'],t1=m['t1'],t2=t2,t3=time.time_ns())
                    sock.sendto(json.dumps(reply).encode(),peer)
                    count+=1
                except (ValueError,TypeError,AttributeError):
                    continue
        except KeyboardInterrupt:
            pass
        print('Timestamp replies:',count,flush=True)


def check(a):
    start=time.monotonic_ns()
    deadline=time.monotonic()+a.seconds
    samples=[]
    attempts=0
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.settimeout(.7)
        sock.connect((a.server,a.port))
        while time.monotonic()<deadline:
            cycle=time.monotonic()
            nonce=secrets.token_hex(16)
            t1=time.time_ns()
            mono1=time.monotonic_ns()
            sock.send(json.dumps(dict(nonce=nonce,t1=t1)).encode())
            attempts+=1
            try:
                raw=sock.recv(1024)
                t4=time.time_ns()
                elapsed=time.monotonic_ns()-mono1
                m=json.loads(raw)
                if m.get('nonce')!=nonce or m.get('t1')!=t1 or any(type(m.get(k)) is not int for k in ('t2','t3')):
                    continue
                row=estimate(t1,m['t2'],m['t3'],t4,elapsed)
                row.update(client_at_ns=t1,client_monotonic_ns=mono1,t1=t1,t2=m['t2'],t3=m['t3'],t4=t4)
                samples.append(row)
            except (socket.timeout,ValueError,KeyError,TypeError,OSError):
                pass
            time.sleep(max(0,.2-(time.monotonic()-cycle)))
    end=time.monotonic_ns()
    report=dict(attempts=attempts,replies=len(samples),server=a.server,
                receiver_stream=stream_summary(a.receiver_log,start,end))
    if samples:
        best=min(samples,key=lambda s:s['rtt_ms'])
        report['round_trip_ms']=distribution([s['rtt_ms'] for s in samples])
        report['offset_estimates_ms']=distribution([s['server_minus_client_ms'] for s in samples])
        report['server_minus_client_offset_ms_at_best_rtt']={k:round(best[k],3) for k in
            ('server_minus_client_ms','lower_ms','upper_ms')}
        report['offset_note']='Midpoint assumes symmetric paths. Bounds assume nonnegative delays and stable clocks during exchange; scheduling is included. Not a safety guarantee.'
    print(json.dumps(report,indent=2),flush=True)
    if a.output:
        a.output.parent.mkdir(parents=True,exist_ok=True)
        a.output.write_text(json.dumps(dict(summary=report,samples=samples),indent=2)+'\n')
        print('Saved',a.output,flush=True)
    if not samples:
        raise SystemExit('No timestamp replies: check server/address/firewall; clocks were not measured.')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    sub=ap.add_subparsers(dest='mode',required=True)
    s=sub.add_parser('serve')
    s.add_argument('--bind',required=True)
    s.add_argument('--allow-peer',action='append',required=True)
    s.add_argument('--seconds',type=float,default=900)
    c=sub.add_parser('check')
    c.add_argument('--server',required=True)
    c.add_argument('--seconds',type=float,default=20)
    c.add_argument('--receiver-log',type=Path,default=Path.home()/'roboracer_ws/data/v2v_logs/received.jsonl')
    c.add_argument('--output',type=Path)
    for p in (s,c):
        p.add_argument('--port',type=int,default=5016)
    a=ap.parse_args()
    if not math.isfinite(a.seconds) or not 0<a.seconds<=1800 or not 1024<=a.port<=65535:
        ap.error('invalid duration or port')
    (serve if a.mode=='serve' else check)(a)


if __name__=='__main__':
    main()
