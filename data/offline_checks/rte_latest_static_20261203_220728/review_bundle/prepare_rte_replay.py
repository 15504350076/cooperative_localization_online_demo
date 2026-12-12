#!/usr/bin/env python3
"""Map previously verified raw FLU inputs to the unchanged official RTE evaluator."""
import argparse
import csv
import hashlib
import heapq
import json
from pathlib import Path
import time
import numpy as np

p=argparse.ArgumentParser();p.add_argument('prior',type=Path);p.add_argument('output',type=Path);args=p.parse_args()
prior=args.prior;out=args.output;began=time.monotonic()
proto=json.loads((prior/'fusion_input_protocol.json').read_text())
dt=np.dtype([('t','<u8'),('received','<u8'),('g','<f8',3),('a','<f8',3)])
rt=np.dtype([('t','<u8'),('received','<u8'),('src','<u4'),('dst','<u4'),('rolling','<u4'),('reserved','<u4'),('distance','<f8')])
imu=[np.fromfile(prior/f'inputs/imu_{b}_raw.bin',dtype=dt) for b in [201,202,203]]
ranges=np.fromfile(prior/'inputs/ranges.bin',dtype=rt)
start=proto['common_start_ns'];end=proto['common_end_ns'];calend=proto['calibration_end_ns']
ranges=ranges[(ranges['t']>=start)&(ranges['t']<=end)]
ranges=ranges[np.argsort(ranges['t'],kind='stable')]
assert all(np.all(np.diff(a['t'].astype(np.int64))>0) for a in imu)

def imu_events(node):
    for i,row in enumerate(imu[node]):yield int(row['t']),0,node,i
def range_events():
    for i,row in enumerate(ranges):yield int(row['t']),1,int(row['src'])-1,i
counts={'I':0,'R':0}
target=out/'recorded_raw_imu_ranges.csv'
with target.open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['kind','timestamp_ns','node_id','target_id']+[f'v{i}' for i in range(10)])
    for j,(t,kind,node,i) in enumerate(heapq.merge(*(imu_events(k) for k in range(3)),range_events())):
        if kind==0:
            row=imu[node][i];values=[*row['g'],*row['a'],0.,0.,0.,0.]
            w.writerow(['I',t,node+1,0]+[format(float(x),'.17g') for x in values]);counts['I']+=1
        else:
            row=ranges[i];w.writerow(['R',t,int(row['src']),int(row['dst']),format(float(row['distance']),'.17g'),.1,0,0,0,0,0,0,0,0]);counts['R']+=1
        if j%200000==0:(out/'preparation_progress.json').write_text(json.dumps({'rows':j,'elapsed_s':time.monotonic()-began}))

# Ideal zero-motion odometry is only a control for the documented motion gate.
times=np.arange(calend,end,20_000_000,dtype=np.int64)
def static_states():
    for t in times:
        for node in range(3):yield int(t),0,node,-1
def post_init_ranges():
    for i,row in enumerate(ranges):
        if row['t']>=calend:yield int(row['t']),1,int(row['src'])-1,i
with (out/'ideal_stationary_odometry_ranges.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['kind','timestamp_ns','node_id','target_id']+[f'v{i}' for i in range(10)])
    for t,kind,node,i in heapq.merge(static_states(),post_init_ranges()):
        if kind==0:w.writerow(['O',t,node+1,0,0,0,0,0,0,0,0,0,0,1])
        else:
            row=ranges[i];w.writerow(['R',t,int(row['src']),int(row['dst']),format(float(row['distance']),'.17g'),.1,0,0,0,0,0,0,0,0])
result={'scope':'unchanged tools/evaluate_rte.cpp with ROS-equivalent 10m initialization motion gate',
 'raw_imu_count':counts['I'],'range_count':counts['R'],'common_start_ns':start,'common_end_ns':end,
 'gyro_and_specific_force_only':True,'AHRS_input':False,'GNSS_input':False,
 'raw_imu_axis_transform':'recorded FRD to FLU diag(1,-1,-1)',
 'local_initialization':'official evaluator independently estimates 10s roll/pitch/gyro bias; independent local origins and yaw zero; no common global yaw or relative pose supplied',
 'geometry_assumptions':'planar, equal local origin heights, zero antenna lever arms; unmeasured',
 'ideal_stationary_control':'zero local p/v, identity local orientation; real range events after 10s; no physical accuracy claim',
 'raw_csv_bytes':target.stat().st_size,'elapsed_s':time.monotonic()-began,
 'derived_input_hashes':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [target,out/'ideal_stationary_odometry_ranges.csv']}}
(out/'replay_protocol.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result))
