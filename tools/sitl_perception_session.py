#!/usr/bin/env python3
"""Own only this experiment's process groups; retain PID/log evidence."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
RUN = Path(os.environ.get('SITL_RUN_DIR', str(ROOT / 'runs/fixed_wing_yaw')))
STAGES = ('agent', 'gazebo', 'px4', 'ros', 'depth', 'yolo', 'yaw')
DEFAULT_STAGES = STAGES[:-1]


def main():
    p = argparse.ArgumentParser()
    p.add_argument('action', choices=['start', 'stop', 'status'])
    p.add_argument('stages', nargs='*', metavar='STAGE')
    a = p.parse_args()
    if any(stage not in STAGES for stage in a.stages):
        p.error('stages must be one of: ' + ', '.join(STAGES))
    RUN.mkdir(parents=True, exist_ok=True)
    manifest = RUN / 'processes.json'
    records = json.loads(manifest.read_text()) if manifest.exists() else {}
    if a.action == 'start':
        for stage in a.stages or DEFAULT_STAGES:
            other = records.get('ros' if stage=='yaw' else 'yaw') if stage in ('ros','yaw') else None
            if other and Path(f'/proc/{other["pid"]}/stat').exists():
                raise RuntimeError('stop the other controller before starting ros/yaw')
            old = records.get(stage)
            if old and Path(f'/proc/{old["pid"]}/stat').exists():
                raise RuntimeError(f'{stage} PID still exists: {old["pid"]}')
            with (RUN / f'{stage}.log').open('a') as log:
                proc = subprocess.Popen(['bash', str(ROOT/'tools/run_fixed_wing_perception.sh'), stage],
                                        cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
            # starttime prevents signalling a recycled PID on a later run.
            starttime = Path(f'/proc/{proc.pid}/stat').read_text().split()[21]
            records[stage] = {'pid': proc.pid, 'starttime': starttime,
                              'started': time.time(), 'log': str(RUN/f'{stage}.log')}
            manifest.write_text(json.dumps(records, indent=2))
            with (RUN/'process_history.jsonl').open('a') as history:
                history.write(json.dumps({'event':'start','stage':stage,**records[stage]})+'\n')
            print(stage, proc.pid, flush=True)
            time.sleep(2)
    elif a.action == 'stop':
        for stage in reversed(a.stages or STAGES):
            row = records.get(stage)
            if not row:
                continue
            stat = Path(f'/proc/{row["pid"]}/stat')
            if stat.exists() and stat.read_text().split()[21] == row['starttime']:
                os.killpg(row['pid'], signal.SIGINT)
                with (RUN/'process_history.jsonl').open('a') as history:
                    history.write(json.dumps({'event':'SIGINT','stage':stage,'pid':row['pid'],'wall':time.time()})+'\n')
                print('SIGINT', stage, row['pid'], flush=True)
    print(json.dumps(records, indent=2))


if __name__ == '__main__':
    main()
