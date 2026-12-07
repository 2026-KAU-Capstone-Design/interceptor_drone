#!/usr/bin/env python3
"""Read-only ownership/domain/UDP audit, required before validation start."""
import json
import os
from pathlib import Path
import re
import subprocess
import socket
import time
import argparse


def audit(prefer_manual=False):
    root=Path(__file__).resolve().parents[1]
    run=Path(os.environ.get('SITL_RUN_DIR',str(root/'runs/fixed_wing_yaw')))
    managed=json.loads((run/'processes.json').read_text()) if (run/'processes.json').exists() else {}
    manual=json.loads((run/'manual_processes.json').read_text()) if (run/'manual_processes.json').exists() else {}
    records={}
    for key in ('agent','px4'):
        for registry in ([manual,managed] if prefer_manual else [managed,manual]):
            row=registry.get(key)
            if row:
                stat=Path(f'/proc/{row["pid"]}/stat')
                if stat.exists() and stat.read_text().split()[21]==row['starttime']:
                    records[key]=row;break
        assert key in records,f'no owned live {key} registered'
    result={'processes':{},'agent_xrce_bind':'0.0.0.0:18888 (not restricted by ROS_LOCALHOST_ONLY)'}
    for key in ('agent','px4'):
        row=records[key];proc=Path(f'/proc/{row["pid"]}')
        assert proc.joinpath('stat').read_text().split()[21]==row['starttime'],'PID ownership changed'
        env=dict(item.decode().split('=',1) for item in proc.joinpath('environ').read_bytes().split(b'\0') if b'=' in item)
        result['processes'][key]={'pid':row['pid'],'exe':os.readlink(proc/'exe'),
            'cwd':os.readlink(proc/'cwd'),'ROS_DOMAIN_ID':env.get('ROS_DOMAIN_ID'),
            'ROS_LOCALHOST_ONLY':env.get('ROS_LOCALHOST_ONLY')}
        assert env.get('ROS_DOMAIN_ID')=='81' and env.get('ROS_LOCALHOST_ONLY')=='1'
        assert Path(result['processes'][key]['exe']).name==('px4' if key=='px4' else 'MicroXRCEAgent')
    deadline=time.monotonic()+20
    while True:
        sockets=subprocess.check_output(['ss','-uapn'],text=True)
        owned=[line for line in sockets.splitlines() if any(f'pid={records[k]["pid"]},' in line for k in ('agent','px4'))]
        if any('ESTAB' in line and '127.0.0.1:18888' in line and f'pid={records["px4"]["pid"]},' in line for line in owned):
            break
        if time.monotonic()>deadline:
            raise AssertionError('local PX4 XRCE connection missing after startup timeout')
        time.sleep(.2)
    result['sockets']=owned
    assert any('ESTAB' in line and '127.0.0.1:18888' in line and f'pid={records["px4"]["pid"]},' in line for line in owned),'local PX4 XRCE connection missing'
    binary=Path(os.environ.get('PX4_AUTOPILOT_DIR',str(Path.home()/'dev/PX4-Autopilot')))/'build/px4_sitl_default/bin'
    for _ in range(50):
        result['client_status']=subprocess.check_output([str(binary/'px4-uxrce_dds_client'),'status'],text=True)
        if 'Running, connected' in result['client_status'] and 'timesync converged: true' in result['client_status']:
            break
        time.sleep(.2)
    assert 'Running, connected' in result['client_status'] and 'timesync converged: true' in result['client_status'],'XRCE session not ready'
    result['px4_domain']=subprocess.check_output([str(binary/'px4-param'),'show','-q','UXRCE_DDS_DOM_ID'],text=True).strip()
    assert result['px4_domain']=='81'
    assert 'Localhost only:      yes' in result['client_status']
    sessions=re.findall(r'session established.*address: ([0-9.:]+)',(run/'agent.log').read_text())
    result['last_agent_client']=sessions[-1] if sessions else None
    assert result['last_agent_client'] and result['last_agent_client'].startswith('127.0.0.1:')
    local_line=next(line for line in owned if 'ESTAB' in line and '127.0.0.1:18888' in line)
    local_port=int(re.findall(r'127\.0\.0\.1:(\d+)',local_line)[0])
    logged_port=int(result['last_agent_client'].rsplit(':',1)[1])
    # v2.4.3 logs IPv4EndPoint::get_port() without ntohs.
    assert logged_port==local_port or socket.ntohs(logged_port)==local_port
    result['canonical_client']=f'127.0.0.1:{local_port}'
    result['agent_log_port_byte_order']='network' if logged_port!=local_port else 'host'
    (run/'connection.json').write_text(json.dumps(result,indent=2))
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--manual',action='store_true',help='prefer foreground-wrapper PID records')
    print(json.dumps(audit(parser.parse_args().manual),indent=2))
