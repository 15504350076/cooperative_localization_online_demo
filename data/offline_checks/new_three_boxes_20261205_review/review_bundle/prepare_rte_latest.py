#!/usr/bin/env python3
import csv
import heapq
import json
import sys
from pathlib import Path
import numpy as np

O=Path(sys.argv[1]);S=json.loads((O/'evaluation_summary.json').read_text());profiles=json.loads((O/'rte_interval_motion_profile.json').read_text())
moving=[x for x in profiles if x['duration_s']>=60 and max(v or 0 for v in x['gnss_xy_extent_m'].values())>=20]
moving.sort(key=lambda x:(-x['duration_s'],x['start_ns']))
cases=[{'name':'startup_prefix','start_ns':S['common_start_ns'],'end_ns':min(S['common_end_ns'],S['common_start_ns']+180_000_000_000),'criterion':'first180s of whole-record common interval, includes initial state and first actual IMU discontinuity'}]
if moving:
    m=moving[0];cases.append({'name':'longest_motion_interval','start_ns':m['start_ns'],'end_ns':min(m['end_ns'],m['start_ns']+300_000_000_000),'criterion':'longest all-three continuous IMU interval with >=20m GNSS XY extent; GNSS used for motion selection only, never filter input/initial position or yaw','first10s_gnss_displacement_m':m['first10s_displacement_m']})
dt=np.dtype([('t','<u8'),('received','<u8'),('gyro','<f8',3),('accel','<f8',3)])
raw=[np.memmap(O/f'inputs/imu_{b}_raw_flu.bin',dtype=dt,mode='r') for b in [201,202,203]]
with (O/'uwb_shared_201.csv').open(encoding='utf-8-sig') as f:ranges=list(csv.DictReader(f))
for c in cases:
    a,b=c['start_ns'],c['end_ns'];imus=[]
    for z in raw:
        lo,hi=np.searchsorted(z['t'],[a,b],side='left');imus.append(z[lo:hi])
    rr=sorted([x for x in ranges if a<=int(x['header_ns'])<=b],key=lambda x:int(x['header_ns']))
    def imugen(node):
        for i,x in enumerate(imus[node]):yield int(x['t']),0,node,i
    def rgen():
        for i,x in enumerate(rr):yield int(x['header_ns']),1,0,i
    path=O/(c['name']+'_rte_input.csv')
    with path.open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['kind','timestamp_ns','node_id','target_id']+[f'v{k}' for k in range(10)])
        for t,kind,n,i in heapq.merge(*(imugen(n) for n in range(3)),rgen()):
            if kind==0:
                x=imus[n][i];w.writerow(['I',t,n+1,0]+[format(float(v),'.17g') for v in [*x['gyro'],*x['accel'],0,0,0,0]])
            else:
                x=rr[i];w.writerow(['R',t,int(x['src']),int(x['dst']),format(float(x['distance_m']),'.17g'),.1,0,0,0,0,0,0,0,0])
    c.update(duration_s=(b-a)/1e9,raw_imu_count=[len(z) for z in imus],range_count=len(rr),input_file=path.name,output_file=c['name']+'_rte_output.csv')
protocol={'scope':'bounded startup/continuous-motion diagnostics using unchanged official evaluator, not a full57min RTE performance claim','cases':cases,'default_conditions':'5s window,10m initialization motion span, .3m residual, .25m translation std,.1rad yaw std, 200ms solve interval; independent10s raw IMU calibration; zero initial local velocity, equal heights, zero lever arms; AHRS/GNSS excluded from estimator','initial_velocity_note':'motion-segment restart may begin at nonzero physical velocity; SDK low-variance static-IMU check alone does not establish zero velocity','receive_time':'modeled zero delay, Header-sorted offline events'}
(O/'rte_cases_protocol.json').write_text(json.dumps(protocol,ensure_ascii=False,indent=2))
print(json.dumps(protocol,ensure_ascii=False))
