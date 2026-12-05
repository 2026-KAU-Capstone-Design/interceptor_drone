#!/usr/bin/env python3
"""Offline stationary depth check against the actual wing visual triangles.

Ray parameter is optical-axis Z (ray optical z=1), exactly as depth images.
Checks the central bbox pixel, not model-origin Euclidean range or collision box.
"""
import json
import os
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np


def main():
    run=Path(__file__).resolve().parents[1]/'runs/fixed_wing_perception'
    data=np.load(run/'stationary_depth.npz')
    sample=json.loads(str(data['sample_json']))
    k,rgb,b=data['depth_k'],data['rgb_k'],sample['bbox']
    u=int(round(k[0]*((b[0]+b[2])/2-rgb[2])/rgb[0]+k[2]))
    v=int(round(k[4]*((b[1]+b[3])/2-rgb[5])/rgb[4]+k[5]))
    px4=Path(os.getenv('PX4_AUTOPILOT_DIR',str(Path.home()/'dev/PX4-Autopilot')))
    mesh=px4/'Tools/simulation/gz/models/standard_vtol/meshes/x8_wing.dae'
    ns={'c':'http://www.collada.org/2005/11/COLLADASchema'}
    tree=E.parse(mesh)
    vertices=np.fromstring(tree.find('.//c:source[@name="position"]/c:float_array',ns).text,sep=' ').reshape(-1,3)*.001
    tri=tree.find('.//c:triangles',ns)
    idx=np.fromstring(tri.find('c:p',ns).text,sep=' ',dtype=int).reshape(-1,2)[:,0].reshape(-1,3)
    # target_standard_vtol/model.sdf base_link_visual pose:
    # 0.53 -1.072 -0.1 pi/2 0 pi, mesh scale .001.
    visual_rotation=np.array([[-1,0,0],[0,0,1],[0,1,0]])
    vertices=vertices@visual_rotation.T+np.array([.53,-1.072,-.1])
    vertices=vertices@np.array(sample['target_rotation']).T+sample['target_world']
    triangles=vertices[idx]
    origin=np.array(sample['camera_world'])
    ray=np.array(sample['body_rotation'])@np.array([1,-(u-k[2])/k[0],-(v-k[5])/k[4]])
    edge1=triangles[:,1]-triangles[:,0];edge2=triangles[:,2]-triangles[:,0]
    h=np.cross(np.broadcast_to(ray,edge2.shape),edge2)
    det=np.einsum('ij,ij->i',edge1,h)
    inv=np.divide(1,det,out=np.zeros_like(det),where=np.abs(det)>1e-10)
    offset=origin-triangles[:,0]
    uu=inv*np.einsum('ij,ij->i',offset,h)
    q=np.cross(offset,edge1);vv=inv*(q@ray)
    zz=inv*np.einsum('ij,ij->i',edge2,q)
    valid=(abs(det)>1e-10)&(uu>=0)&(vv>=0)&(uu+vv<=1)&(zz>0)
    if not valid.any():
        raise RuntimeError('central bbox ray does not intersect the wing visual')
    truth=float(zz[valid].min());measured=float(data['depth'][v,u])
    # Also compare medians over identical sampled bbox pixels. The node uses
    # every valid pixel; this independent mesh check uses a two-pixel grid.
    left=int(np.floor(k[0]*(b[0]-rgb[2])/rgb[0]+k[2]))
    right=int(np.ceil(k[0]*(b[2]-rgb[2])/rgb[0]+k[2]))
    top=int(np.floor(k[4]*(b[1]-rgb[5])/rgb[4]+k[5]))
    bottom=int(np.ceil(k[4]*(b[3]-rgb[5])/rgb[4]+k[5]))
    mesh_depths=[];sensor_depths=[]
    rot=np.array(sample['body_rotation'])
    for vv_pixel in range(max(0,top),min(480,bottom),2):
        for uu_pixel in range(max(0,left),min(640,right),2):
            sensor=float(data['depth'][vv_pixel,uu_pixel])
            if not np.isfinite(sensor) or not .2<sensor<19.1:
                continue
            ray=rot@np.array([1,-(uu_pixel-k[2])/k[0],-(vv_pixel-k[5])/k[4]])
            h=np.cross(np.broadcast_to(ray,edge2.shape),edge2)
            det=np.einsum('ij,ij->i',edge1,h)
            inv=np.divide(1,det,out=np.zeros_like(det),where=np.abs(det)>1e-10)
            uu=inv*np.einsum('ij,ij->i',offset,h);vv=inv*np.einsum('ij,j->i',q,ray)
            zz=inv*np.einsum('ij,ij->i',edge2,q)
            valid=(abs(det)>1e-10)&(uu>=0)&(vv>=0)&(uu+vv<=1)&(zz>0)
            if valid.any():
                mesh_depths.append(float(zz[valid].min()));sensor_depths.append(sensor)
    report={'definition':'optical-axis Z to visual surface, central bbox depth pixel',
            'depth_pixel':[u,v],'mesh_ray_z_m':truth,'depth_pixel_z_m':measured,
            'absolute_error_m':abs(truth-measured),'node_roi_median_z_m':sample['distance_m'],
            'model_origin_axial_z_m':sample['origin_axial_z_m'],
            'model_origin_euclidean_m':sample['origin_euclidean_m'], 'mesh':str(mesh)}
    report.update(roi_compared_pixels=len(mesh_depths),
                  roi_mesh_median_z_m=float(np.median(mesh_depths)),
                  roi_sensor_median_z_m=float(np.median(sensor_depths)))
    (run/'geometry.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
    assert np.isfinite(measured) and abs(truth-measured)<.03, report


if __name__=='__main__':
    main()
