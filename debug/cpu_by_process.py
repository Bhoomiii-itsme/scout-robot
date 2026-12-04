#!/usr/bin/env python3
"""CPU per process over N seconds (default 20), grouped by node name; run on the Jetson HOST as root
(sudo python3 debug/cpu_by_process.py [seconds]) so container processes are seen too. 600% = all 6 cores.
Written 5 Dec 2026 for the load cuts: measure before and after each change."""
import collections, os, sys, time
def snap():
    d={}
    for p in os.listdir('/proc'):
        if not p.isdigit(): continue
        try:
            s=open(f'/proc/{p}/stat').read(); name=s[s.index('(')+1:s.rindex(')')]
            f=s[s.rindex(')')+2:].split()
            cmd=open(f'/proc/{p}/cmdline','rb').read().replace(b'\0',b' ').decode(errors='replace')
            d[p]=(int(f[11])+int(f[12]), name, cmd)
        except Exception: pass
    return d
def label(name, cmd):
    for k in ['realsense2_camera','rgbd_odometry','rtabmap','gyro_bias','agent_system','smolvlm','safety_monitor','web_console','base_controller','controller_server','planner_server','lifecycle_manager','radio_link','ekf_node','bt_navigator','behavior_server','velocity_smoother','cmd_vel_gate','operator_drive','depthimage','robot_state_publisher','polkitd','dbus-daemon','NetworkManager','object_memory','scout_power_log','dockerd','containerd']:
        if k in cmd or k in name: return k
    return name
a=snap(); t=time.time(); time.sleep(float(sys.argv[1]) if len(sys.argv) > 1 else 20.0); b=snap(); dt=time.time()-t
tot=collections.Counter()
for p,(tk,n,c) in b.items():
    if p in a: tot[label(n,c)]+=(tk-a[p][0])/100/dt*100
for k,v in tot.most_common(18): print(f'{v:6.1f}%  {k}')
print(f'{sum(tot.values()):6.1f}%  TOTAL (600% = all 6 cores)'); print('load', open('/proc/loadavg').read().split()[:3])
