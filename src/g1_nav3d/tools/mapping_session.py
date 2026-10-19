#!/usr/bin/env python3
"""Wait for FAST-LIO's final save, then crop the new PCD, including on Ctrl+C."""
import argparse
from pathlib import Path
import signal
import subprocess
import sys

from fast_lio_localization.map_height import load_policy,prepare_pcd


def identity(path):
    try:
        s=path.stat();return (s.st_ino,s.st_size,s.st_mtime_ns)
    except FileNotFoundError:return None


def run(command, pcd, config):
    pcd=Path(pcd);before=identity(pcd)
    child=subprocess.Popen(command,start_new_session=True)
    old={}
    def forward(signum,frame):
        try:
            import os
            os.killpg(child.pid,signum)
        except ProcessLookupError:pass
    for sig in (signal.SIGINT,signal.SIGTERM):old[sig]=signal.signal(sig,forward)
    try:
        result=child.wait()
        if identity(pcd)!=before and pcd.is_file() and pcd.stat().st_size:
            report=prepare_pcd(pcd,load_policy(config))
            print(f"地图保存后自动去房顶完成：保留 {report.get('kept_points')} 点，移除 {report.get('removed_points')} 点",flush=True)
        elif result==0:
            print('本次没有生成新 PCD，保留原地图。',flush=True)
        return result if result>=0 else 128-result
    finally:
        for sig,handler in old.items():signal.signal(sig,handler)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pcd',required=True);p.add_argument('--config',required=True)
    p.add_argument('command',nargs=argparse.REMAINDER)
    args=p.parse_args();cmd=args.command
    if cmd and cmd[0]=='--':cmd=cmd[1:]
    if not cmd:p.error('Missing mapping launch command')
    return run(cmd,args.pcd,args.config)


if __name__=='__main__':sys.exit(main())
