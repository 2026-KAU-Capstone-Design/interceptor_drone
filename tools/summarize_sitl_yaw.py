#!/usr/bin/env python3
"""Summarize independent trial evidence and plot image error/position hold."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import argparse


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--static-label',default='static_01')
    parser.add_argument('--moving-label',default='moving_01')
    args=parser.parse_args()
    run=Path(__file__).resolve().parents[1]/'runs/fixed_wing_yaw'
    report={}
    traces={}
    for result in sorted(run.glob('*_result.json')):
        label=result.stem.removesuffix('_result')
        d=json.loads(result.read_text())
        trace=[json.loads(line) for line in (run/f'{label}.jsonl').read_text().splitlines()]
        active=[r for r in trace if r['event']=='SAMPLE' and r['phase'] in ('HOVER','YAW')]
        yaw=[r for r in active if r['phase']=='YAW']
        handover=next((r for r in trace if r['event']=='OUTPUTS_STOPPED' and r['phase']=='LAND_MONITOR'),None)
        landed=next((r for r in trace if r['event']=='LANDED_DISARMED'),None)
        sp=json.loads((run/f'{label}_messages.json').read_text())
        sp=[r for r in sp if r['type']=='setpoint']
        report[label]={k:d.get(k) for k in ('before_start_counts','counts','after_complete_delta','final_status',
            'final_land','publisher_counts','yaw_metrics','max_xy_error_hover_yaw','max_altitude_error_hover_yaw','active_target_valid_fraction')}
        report[label].update(reason=d['last_sample'].get('reason'),
            max_pair_ros_age_ms=max((r['pair_ros_age_ms'] for r in active if r.get('pair_ros_age_ms') is not None),default=None),
            yaw_full_rms_px=float(np.sqrt(np.mean([r['dx']**2 for r in yaw]))) if yaw else None,
            yaw_full_max_abs_px=max((abs(r['dx']) for r in yaw),default=None),
            position_setpoints_only=all(all(v is not None for v in r['position']) and all(v is None for v in r['velocity']) for r in sp),
            constant_xyz_setpoint=bool(sp) and bool(max(np.ptp(np.array([r['position'] for r in sp]),axis=0))<1e-6),
            outputs_stopped_wall=handover['wall'] if handover else None,
            landed_disarmed_wall=landed['wall'] if landed else None)
        traces[label]=yaw
    (run/'validation_summary.json').write_text(json.dumps(report,indent=2))
    if args.static_label not in traces or args.moving_label not in traces:
        print(json.dumps(report,indent=2))
        return
    fig,axes=plt.subplots(2,3,figsize=(13,6),layout='constrained')
    for row,label in enumerate((args.static_label,args.moving_label)):
        samples=traces[label];t=np.array([r['wall']-samples[0]['wall'] for r in samples])
        axes[row,0].plot(t,[r['dx'] for r in samples]);axes[row,0].axhline(0,color='k',lw=.5)
        axes[row,0].set_ylabel(label+'\nHorizontal error [px]')
        axes[row,1].plot(t,np.degrees([r['yaw_actual']-samples[0]['yaw_actual'] for r in samples]),label='actual')
        axes[row,1].plot(t,np.degrees([r['yaw_goal']-samples[0]['yaw_actual'] for r in samples]),label='setpoint')
        axes[row,1].set_ylabel('Yaw change [deg]');axes[row,1].legend()
        axes[row,2].plot(t,[r['xy_error'] for r in samples],label='XY error')
        axes[row,2].plot(t,[r['altitude']-r['target_altitude'] for r in samples],label='altitude error')
        axes[row,2].set_ylabel('Position error [m]');axes[row,2].legend()
        for ax in axes[row]: ax.set_xlabel('Yaw phase elapsed [s]');ax.grid(alpha=.25)
    fig.savefig(run/'yaw_validation.png',dpi=150)
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    main()
