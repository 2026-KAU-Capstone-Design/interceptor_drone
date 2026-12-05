#!/usr/bin/env python3
"""Register foreground wrappers for connection audit, never for group killing."""
import fcntl
import json
from pathlib import Path
import sys


def main():
    stage,pid,run=sys.argv[1:]
    if stage not in ('agent','px4'):
        raise ValueError(stage)
    registry=Path(run)/'manual_processes.json'
    with registry.open('a+') as f:
        fcntl.flock(f,fcntl.LOCK_EX)
        f.seek(0);text=f.read();records=json.loads(text) if text else {}
        records[stage]={'pid':int(pid),'starttime':Path(f'/proc/{pid}/stat').read_text().split()[21]}
        f.seek(0);json.dump(records,f,indent=2);f.truncate()


if __name__=='__main__':
    main()
