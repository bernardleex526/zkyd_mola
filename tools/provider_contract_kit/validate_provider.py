#!/usr/bin/env python3
import argparse, subprocess, sys, time

REQUIRED={
 "mapping":{"frame_v1","runtime_status_v1","provider_info","reset_session"},
 "localization":{"localization_pose_v1","runtime_status_v1","provider_info","reset_session"},
 "validation":{"runtime_status_v1","provider_info"},
}

def ros2(*args):
    return subprocess.run(["ros2",*args],text=True,capture_output=True,check=False)

def main():
    p=argparse.ArgumentParser(); p.add_argument('--namespace',required=True); p.add_argument('--mode',choices=REQUIRED,required=True); p.add_argument('--timeout',type=float,default=10.0); a=p.parse_args()
    ns='/'+a.namespace.strip('/'); deadline=time.monotonic()+a.timeout; missing=set(REQUIRED[a.mode])
    while time.monotonic()<deadline:
        topics=set(ros2('topic','list').stdout.splitlines()); services=set(ros2('service','list').stdout.splitlines())
        present=set()
        for name in list(missing):
            endpoint=f"{ns}/{name}"
            if endpoint in topics or endpoint in services: present.add(name)
        missing-=present
        if not missing: break
        time.sleep(.25)
    if missing:
        print('missing endpoints:',sorted(missing),file=sys.stderr); return 2
    info=ros2('service','call',f'{ns}/provider_info','slam_interfaces/srv/GetProviderInfo','{}')
    if info.returncode or 'success=true' not in info.stdout.replace(' ','').lower():
        print(info.stdout+info.stderr,file=sys.stderr); return 3
    global_tf=ros2('node','info',ns.rsplit('/',1)[-1]).stdout
    if '/tf ' in global_tf or '/tf_static ' in global_tf:
        print('provider must not publish canonical TF',file=sys.stderr); return 4
    print(f'provider contract passed: {ns} ({a.mode})'); return 0
if __name__=='__main__': raise SystemExit(main())
