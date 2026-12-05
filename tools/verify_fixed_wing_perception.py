#!/usr/bin/env python3
"""Bounded passive probe: save rates, calibration, pairs, poses and RGB evidence.

Only --motion sends Gazebo set_pose requests, never PX4/ROS control messages.
Motion is a 0.25 m/s lateral sine, with no flight of either model.
"""
import argparse
from collections import Counter, deque
import json
import math
from pathlib import Path
import time
import subprocess
import sys
import os

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from rcl_interfaces.srv import GetParameters
from interceptor_interfaces.msg import TargetDetection, TargetDistance
from px4_msgs.msg import VehicleCommand, OffboardControlMode, TrajectorySetpoint, VehicleStatus
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean


def rotation(q):
    x,y,z,w = q.x,q.y,q.z,q.w
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=20)
    ap.add_argument('--label', default='stationary')
    ap.add_argument('--motion', action='store_true')
    args = ap.parse_args()
    out = Path(os.environ.get('SITL_RUN_DIR', str(Path(__file__).resolve().parents[1]/'runs/fixed_wing_yaw')))
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    n = rclpy.create_node('fixed_wing_passive_probe')
    n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    counts = Counter()
    frames, infos, sequences, detections, samples, poses = {}, {}, {}, {}, [], {}
    subscriptions = []
    pose_frames = deque(maxlen=300)
    captured = []

    def on_pose(msg):
        row = {}
        for p in msg.pose:
            if p.name in ('x500_depth_0','target_standard_vtol'):
                row[p.name] = ([p.position.x,p.position.y,p.position.z], rotation(p.orientation))
        if row:
            poses.update(row)
            pose_frames.append((msg.header.stamp.sec*10**9+msg.header.stamp.nsec, dict(poses)))

    gz = GzNode()
    gz.subscribe(Pose_V, '/world/simple_moving_vtol_target/pose/info', on_pose)

    def image(msg, key):
        counts[key] += 1
        frames[key] = msg
        sequences.setdefault(key, []).append(stamp(msg))

    def info(msg, key):
        infos[key] = {'width':msg.width,'height':msg.height,'k':list(msg.k),
                      'd':list(msg.d),'frame_id':msg.header.frame_id}

    def detection(msg):
        counts['detections'] += 1
        counts['class1_detected'] += int(msg.detected and msg.class_id == 1)
        detections[stamp(msg)] = msg
        if len(detections)>200:
            detections.pop(next(iter(detections)))

    def distance(msg):
        counts['distance_messages'] += 1
        counts['distance_valid'] += int(msg.valid)
        det = detections.get(stamp(msg))
        if not msg.valid or det is None:
            return
        row = {'stamp_ns':stamp(msg),'distance_m':msg.distance_m,'sync_ms':msg.sync_diff_ms,
               'class_id':det.class_id,'confidence':det.confidence,
               'bbox':[det.x1,det.y1,det.x2,det.y2], 'frame_id':msg.header.frame_id}
        ps = min(pose_frames, key=lambda p: abs(p[0]-stamp(msg)))[1] if pose_frames else {}
        if 'x500_depth_0' in ps and 'target_standard_vtol' in ps:
            pos, rot = ps['x500_depth_0']
            cam = np.array(pos) + rot @ np.array([.13233, 0, .26078])
            delta = np.array(ps['target_standard_vtol'][0])-cam
            row['origin_axial_z_m'] = float((rot.T @ delta)[0])
            row['origin_euclidean_m'] = float(np.linalg.norm(delta))
            row['camera_world'] = cam.tolist()
            row['target_world'] = ps['target_standard_vtol'][0]
            row['body_rotation'] = rot.tolist()
            row['target_rotation'] = ps['target_standard_vtol'][1].tolist()
        samples.append(row)
        if 'rgb' in frames and 'depth' in frames and 'rgb' in infos and 'depth' in infos and len(samples)>=10 and not captured:
            captured.append(True)
            im=frames['rgb']
            arr=np.frombuffer(im.data,np.uint8).reshape(im.height,im.step)[:,:im.width*3].reshape(im.height,im.width,3)
            arr=cv2.cvtColor(arr,cv2.COLOR_RGB2BGR) if im.encoding=='rgb8' else arr.copy()
            x1,y1,x2,y2=map(int,row['bbox'])
            cv2.rectangle(arr,(x1,y1),(x2,y2),(0,255,0),3)
            cv2.putText(arr,f'class 1 fixed_wing_uav Z={msg.distance_m:.3f}m sync={msg.sync_diff_ms:.1f}ms',
                        (30,45),cv2.FONT_HERSHEY_SIMPLEX,1,(0,255,0),2)
            cv2.imwrite(str(out/f'{args.label}.jpg'),arr)
            if 'depth' in frames:
                dm=frames['depth']
                depth=np.frombuffer(dm.data,np.float32).reshape(dm.height,dm.step//4)[:,:dm.width]
                np.savez(out/f'{args.label}_depth.npz',depth=depth,
                         rgb_k=infos['rgb']['k'],depth_k=infos['depth']['k'],
                         sample_json=json.dumps(row))

    for topic,typ,cb,q in [
        ('/camera/image',Image,lambda m:image(m,'rgb'),10),
        ('/depth_camera',Image,lambda m:image(m,'depth'),10),
        ('/camera/camera_info',CameraInfo,lambda m:info(m,'rgb'),10),
        ('/depth/camera_info',CameraInfo,lambda m:info(m,'depth'),10),
        ('/target/detection',TargetDetection,detection,10),
        ('/target/distance_stamped',TargetDistance,distance,10),
        ('/fmu/in/vehicle_command',VehicleCommand,lambda m:counts.update(['flight_commands']),qos_profile_sensor_data),
        ('/fmu/in/offboard_control_mode',OffboardControlMode,lambda m:counts.update(['offboard_messages']),qos_profile_sensor_data),
        ('/fmu/in/trajectory_setpoint',TrajectorySetpoint,lambda m:counts.update(['setpoints']),qos_profile_sensor_data),
        ('/fmu/out/vehicle_status_v1',VehicleStatus,lambda m:counts.update(['armed_samples' if m.arming_state==2 else 'disarmed_samples']),qos_profile_sensor_data),
    ]:
        subscriptions.append(n.create_subscription(typ,topic,cb,q))
    start=time.monotonic()
    motion=None
    if args.motion:
        motion_log=(out/'motion.log').open('w')
        motion=subprocess.Popen([sys.executable,str(Path(__file__).with_name('move_sitl_perception_target.py')),
                                 '--duration',str(args.duration)],stdout=motion_log,stderr=subprocess.STDOUT)
        (out/'motion_process.json').write_text(json.dumps({'pid':motion.pid,'duration_s':args.duration}))
    while time.monotonic()-start < args.duration:
        rclpy.spin_once(n,timeout_sec=.01)
    if motion:
        motion.wait(timeout=3)
        motion_log.close()
    report={'label':args.label,'duration_wall_s':args.duration,'counts':dict(counts),
            'camera_info':infos,'images':{},'samples':samples,'publisher_counts':{}}
    for key,msg in frames.items():
        seq=np.array(sequences[key],dtype=np.float64)/1e9
        dt=np.diff(seq)
        report['images'][key]={'width':msg.width,'height':msg.height,'encoding':msg.encoding,
                              'frame_id':msg.header.frame_id,'frames':len(seq),
                              'sim_hz':float(1/np.mean(dt)) if len(dt) else 0,
                              'wall_hz':len(seq)/args.duration}
    for t in ['/clock','/camera/image','/depth_camera','/camera/camera_info','/depth/camera_info',
              '/target/detection','/target/distance_stamped','/fmu/out/vehicle_status_v1']:
        report['publisher_counts'][t]=n.count_publishers(t)
    report['parameters']={}
    for node_name,names in [('intercept',['enable_flight','use_sim_time','target_mode','control_mode']),
                            ('depth_distance_node',['use_sim_time']),('yolo_live_detector',['use_sim_time'])]:
        client=n.create_client(GetParameters,f'/{node_name}/get_parameters')
        if client.wait_for_service(timeout_sec=3):
            request=GetParameters.Request();request.names=names
            future=client.call_async(request)
            rclpy.spin_until_future_complete(n,future,timeout_sec=3)
            if future.done() and future.result():
                report['parameters'][node_name]={name:(value.bool_value if value.type==1 else value.string_value)
                                                   for name,value in zip(names,future.result().values)}
        n.destroy_client(client)
    (out/f'{args.label}.json').write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='samples'},indent=2))
    print('valid paired samples',len(samples))
    gz.unsubscribe('/world/simple_moving_vtol_target/pose/info')
    del gz
    time.sleep(.1)
    n.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    main()
