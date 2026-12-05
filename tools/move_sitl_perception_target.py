#!/usr/bin/env python3
"""Bounded 0.25 m/s lateral motion, Gazebo set_pose only (no ROS/PX4)."""
import argparse
import json
import math
import time
from gz.transport13 import Node
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--duration',type=float,default=20)
    a=p.parse_args()
    node=Node();start=time.monotonic();ok_count=total=0
    while time.monotonic()-start<a.duration:
        t=time.monotonic()-start
        msg=Pose();msg.name='target_standard_vtol'
        msg.position.x=8.;msg.position.y=.5*math.sin(.5*t);msg.position.z=1.2
        msg.orientation.z=1.;msg.orientation.w=0.
        ok, reply=node.request('/world/simple_moving_vtol_target/set_pose',msg,Pose,Boolean,500)
        total+=1;ok_count+=int(ok and reply.data)
        time.sleep(.05)
    print(json.dumps({'requests':total,'successful':ok_count,'max_speed_m_s':.25}),flush=True)


if __name__=='__main__':
    main()
