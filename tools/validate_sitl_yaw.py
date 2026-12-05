#!/usr/bin/env python3
"""Bounded local SITL validation; only publishes explicit /sitl start/stop.

The controller owns all flight messages. This probe records independent PX4
status, ACKs, outgoing messages and airborne RGB images, plus controller trace.
"""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from px4_msgs.msg import (VehicleStatus, VehicleCommand, VehicleCommandAck,
                          VehicleLandDetected, TrajectorySetpoint, OffboardControlMode)
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean
from audit_sitl_connection import audit

ROOT=Path(__file__).resolve().parents[1]
RUN=Path(os.environ.get('SITL_RUN_DIR',str(ROOT/'runs/fixed_wing_yaw')))


def rows(path):
    result=[]
    if path.exists():
        for line in path.read_text().splitlines():
            try: result.append(json.loads(line))
            except json.JSONDecodeError: pass
    return result


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--trial',choices=['observe','hover','yaw'],default='observe')
    ap.add_argument('--label',required=True)
    ap.add_argument('--target-y',type=float,default=.5)
    ap.add_argument('--moving',action='store_true')
    ap.add_argument('--abort-after',type=float,default=-1)
    ap.add_argument('--drop-after',type=float,default=-1)
    args=ap.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='81' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('source the committed SITL environment first')
    connection=audit()
    trace=RUN/f'{args.label}.jsonl'
    if trace.exists():
        raise RuntimeError('choose a new label to preserve earlier trial evidence')
    manager=[sys.executable,str(ROOT/'tools/sitl_perception_session.py')]
    subprocess.run(manager+['stop','ros','yaw'],check=True,stdout=subprocess.DEVNULL)
    time.sleep(2)
    env=dict(os.environ,SITL_TRIAL=args.trial,SITL_LABEL=args.label)
    subprocess.run(manager+['start','yaw'],check=True,env=env,stdout=subprocess.DEVNULL)
    gz=GzNode()
    def place(y):
        p=Pose();p.name='target_standard_vtol';p.position.x=8.;p.position.y=y;p.position.z=1.2
        p.orientation.z=1.;p.orientation.w=0.
        ok,reply=gz.request('/world/simple_moving_vtol_target/set_pose',p,Pose,Boolean,1000)
        if not ok or not reply.data: raise RuntimeError('Gazebo target placement failed')
    place(args.target_y)
    rclpy.init()
    n=rclpy.create_node('sitl_trial_passive_monitor')
    start_pub=n.create_publisher(Bool,'/sitl/start',1)
    stop_pub=n.create_publisher(Bool,'/sitl/stop',1)
    counts=Counter();messages=[];acks=[];status={};land={};frame=[None];subscriptions=[]
    phase=['WAITING']
    def received(name,msg):
        counts[name]+=1
        if name=='command': messages.append({'type':name,'phase':phase[0],'wall':time.monotonic(),'command':msg.command})
        elif name=='setpoint': messages.append({'type':name,'phase':phase[0],'wall':time.monotonic(),
            'position':[float(x) if math.isfinite(x) else None for x in msg.position],
            'velocity':[float(x) if math.isfinite(x) else None for x in msg.velocity],
            'yaw':float(msg.yaw) if math.isfinite(msg.yaw) else None})
    def on_status(m): status.update(armed=m.arming_state,nav=m.nav_state,failsafe=m.failsafe,preflight=m.pre_flight_checks_pass)
    def on_land(m): land.update(landed=m.landed,wall=time.monotonic())
    for topic,typ,cb,q in [
        ('/fmu/out/vehicle_status_v1',VehicleStatus,on_status,qos_profile_sensor_data),
        ('/fmu/out/vehicle_land_detected',VehicleLandDetected,on_land,qos_profile_sensor_data),
        ('/fmu/out/vehicle_command_ack',VehicleCommandAck,lambda m:acks.append({'command':m.command,'result':m.result}),qos_profile_sensor_data),
        ('/fmu/in/vehicle_command',VehicleCommand,lambda m:received('command',m),qos_profile_sensor_data),
        ('/fmu/in/trajectory_setpoint',TrajectorySetpoint,lambda m:received('setpoint',m),qos_profile_sensor_data),
        ('/fmu/in/offboard_control_mode',OffboardControlMode,lambda m:received('offboard',m),qos_profile_sensor_data),
        ('/camera/image',Image,lambda m:frame.__setitem__(0,m),qos_profile_sensor_data),
    ]:
        subscriptions.append(n.create_subscription(typ,topic,cb,q))
    begin=time.monotonic();sent=False;action=False;yaw_start=None;motion=None;saved=set()
    before=None;after=None;end_wall=None;latest={};pub_counts={};last_graph=0;released_wall=None
    try:
        while time.monotonic()-begin<100:
            rclpy.spin_once(n,timeout_sec=.03)
            now=time.monotonic()
            data=rows(trace)
            samples=[r for r in data if r.get('event')=='SAMPLE']
            if samples: latest=samples[-1]
            current=latest.get('phase','WAITING')
            if current!=phase[0]:
                print(args.label,current,latest.get('reason'),flush=True)
                phase[0]=current
                if current=='RELEASED': released_wall=now
            if now-last_graph>1:
                pub_counts={t:n.count_publishers(t) for t in ['/fmu/in/vehicle_command','/fmu/in/trajectory_setpoint','/fmu/in/offboard_control_mode']}
                last_graph=now
            if not sent and now-begin>4 and latest and latest.get('px4_input_error') is None and status.get('preflight'):
                connection=audit()
                before=dict(counts)
                if any(counts.values()): raise AssertionError('flight outputs before explicit start')
                if any(v!=1 for v in pub_counts.values()): raise AssertionError(f'duplicate/missing publishers {pub_counts}')
                start_pub.publish(Bool(data=True));sent=True
                print(args.label,'START_REQUEST',flush=True)
            if args.trial=='observe' and sent and now-begin>8:
                stop_pub.publish(Bool(data=True))
                if end_wall is None: end_wall=now
            if current=='YAW':
                if yaw_start is None:
                    yaw_start=now
                    if args.moving:
                        log=(RUN/f'{args.label}_motion.log').open('w')
                        motion=subprocess.Popen([sys.executable,str(ROOT/'tools/move_sitl_perception_target.py'),'--duration','12'],stdout=log,stderr=subprocess.STDOUT)
                        log.close()
                if not action and args.abort_after>=0 and now-yaw_start>=args.abort_after:
                    stop_pub.publish(Bool(data=True));action=True
                if not action and args.drop_after>=0 and now-yaw_start>=args.drop_after:
                    place(50);action=True
            if current in ('HOVER','YAW') and current not in saved and frame[0] is not None:
                msg=frame[0]
                arr=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
                image=cv2.cvtColor(arr,cv2.COLOR_RGB2BGR)
                cv2.putText(image,f'{args.label} {current} alt={latest.get("altitude",0):.2f}m dx={latest.get("dx",0):.1f}px',
                            (20,40),cv2.FONT_HERSHEY_SIMPLEX,1,(0,255,0),2)
                cv2.imwrite(str(RUN/f'{args.label}_{current.lower()}.jpg'),image);saved.add(current)
            if current=='COMPLETE' and end_wall is None:
                end_wall=now;after=dict(counts)
            if end_wall and now-end_wall>2:
                break
            if current=='RELEASED' and args.trial!='observe' and released_wall is not None and now-released_wall>10:
                break
        data=rows(trace);samples=[r for r in data if r.get('event')=='SAMPLE']
        active=[r for r in samples if r['phase'] in ('HOVER','YAW')]
        yaw=[r for r in active if r['phase']=='YAW' and r['target_valid']]
        stats={}
        if yaw:
            first=[r['dx'] for r in yaw if r['wall']-yaw[0]['wall']<1]
            final=[r['dx'] for r in yaw if yaw[-1]['wall']-r['wall']<3]
            stats={'initial_abs_dx_mean':float(np.mean(np.abs(first))),
                   'final_abs_dx_mean':float(np.mean(np.abs(final))),
                   'final_dx_rms':float(np.sqrt(np.mean(np.square(final)))),
                   'yaw_delta_rad':math.remainder(yaw[-1]['yaw_actual']-yaw[0]['yaw_actual'],2*math.pi),
                   'max_abs_yaw_rate':max(abs(r['yaw_rate_command']) for r in yaw)}
        summary={'label':args.label,'trial':args.trial,'arguments':vars(args),'before_start_counts':before,
                 'counts':dict(counts),'after_complete_delta':{k:counts[k]-after.get(k,0) for k in counts} if after else None,
                 'final_status':status,'final_land':land,'publisher_counts':pub_counts,
                 'last_sample':latest,'acks':acks,'yaw_metrics':stats,
                 'max_xy_error_hover_yaw':max((r['xy_error'] for r in active),default=None),
                 'max_altitude_error_hover_yaw':max((abs(r['altitude']-r['target_altitude']) for r in active),default=None),
                 'active_target_valid_fraction':float(np.mean([r['target_valid'] for r in active])) if active else None,
                 'trace':str(trace),'code':str(ROOT/'ros2_ws/src/interceptor_control/interceptor_control/sitl_yaw.py'),
                 'connection':connection}
        (RUN/f'{args.label}_result.json').write_text(json.dumps(summary,indent=2))
        (RUN/f'{args.label}_messages.json').write_text(json.dumps(messages,indent=2))
        print(json.dumps(summary,indent=2),flush=True)
        if args.trial=='observe':
            assert not any(counts.values()),'observer emitted flight outputs'
        else:
            assert latest.get('phase')=='COMPLETE' and status.get('armed')==1 and land.get('landed'),'landing/disarm not confirmed'
            assert not any(summary['after_complete_delta'].values()),'outputs after completion'
    finally:
        if motion and motion.poll() is None:
            motion.terminate();motion.wait(timeout=3)
        n.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    main()
