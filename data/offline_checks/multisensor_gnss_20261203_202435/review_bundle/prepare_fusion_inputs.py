#!/usr/bin/env python3
"""Prepare derived, explicitly framed inputs without altering original ROS bags."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sqlite3
import sys
import time

import numpy as np

ROOT = Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
PRIOR = ROOT/'data/offline_checks/latest_three_boxes_20261203_184904'
GROUP = ROOT/'data/field_support_20261202/static_10min_three_groups/第1组'
sys.path.insert(0, str(PRIOR))
from quality_recheck import imu_values

DTYPE = np.dtype([('stamp_ns','<u8'),('receive_ns','<u8'),('gyro','<f8',(3,)),('accel','<f8',(3,))])
RANGE_DTYPE = np.dtype([('stamp_ns','<u8'),('receive_ns','<u8'),('src','<u4'),('dst','<u4'),('rolling','<u4'),('reserved','<u4'),('distance_m','<f8')])


def main():
    parser=argparse.ArgumentParser();parser.add_argument('output',type=Path);a=parser.parse_args()
    out=a.output.resolve();(out/'inputs').mkdir(exist_ok=False)
    started=time.time();arrays={};summary={'imu_axes':'FLU = diag(1,-1,-1) times recorded FRD','orientation_input':'not read or used','imu':{}}
    for box in [201,202,203]:
        path=GROUP/f'盒{box}/data/imu_camera/imu_camera_0.db3'
        db=sqlite3.connect(path.as_uri()+'?mode=ro',uri=True)
        tid=db.execute("select id from topics where name='/imu/raw'").fetchone()[0]
        count=db.execute('select count(*) from messages where topic_id=?',(tid,)).fetchone()[0]
        arr=np.empty(count,dtype=DTYPE)
        for i,(rec,blob) in enumerate(db.execute('select timestamp,data from messages where topic_id=? order by id',(tid,))):
            stamp,frame,gyro,accel=imu_values(blob)
            arr['stamp_ns'][i]=stamp;arr['receive_ns'][i]=rec
            arr['gyro'][i]=np.array(gyro)*[1,-1,-1];arr['accel'][i]=np.array(accel)*[1,-1,-1]
        db.close();arrays[box]=arr
        summary['imu'][str(box)]={'raw_count':count,'first_ns':int(arr['stamp_ns'][0]),'last_ns':int(arr['stamp_ns'][-1])}
        print('read',box,count,flush=True)
    start=max(int(a['stamp_ns'][0]) for a in arrays.values())
    finish=min(int(a['stamp_ns'][-1]) for a in arrays.values())
    calibration_end=start+10_000_000_000
    summary.update({'common_start_ns':start,'calibration_end_ns':calibration_end,'common_end_ns':finish,'calibration_duration_s':10})
    with (PRIOR/'quality/reference201_uwb_records.csv').open(encoding='utf-8-sig') as f:
        source=list(csv.DictReader(f))
    ranges=np.zeros(len(source),dtype=RANGE_DTYPE)
    seed={e:[] for e in [(1,2),(1,3),(2,3)]}
    for i,r in enumerate(source):
        for dest,key in [('stamp_ns','stamp_ns'),('receive_ns','record_ns'),('src','src'),('dst','dst'),('rolling','rolling')]:ranges[dest][i]=int(r[key])
        ranges['distance_m'][i]=float(r['distance_m'])
        if start<=int(r['stamp_ns'])<calibration_end and float(r['distance_m'])>0:
            seed[tuple(sorted([int(r['src']),int(r['dst'])]))].append(float(r['distance_m']))
    d12,d13,d23=[float(np.median(seed[e])) for e in [(1,2),(1,3),(2,3)]]
    x=(d12*d12+d13*d13-d23*d23)/(2*d12);y=np.sqrt(d13*d13-x*x)
    positions=[[0.,0.,0.],[d12,0.,0.],[x,float(y),0.]]
    summary['uwb_seed']={'source':'reference201 raw ranges during first common 10 seconds, positive values, no GNSS','distances_m':[d12,d13,d23],'position_m':positions,'counts':{str(e):len(v) for e,v in seed.items()}}
    with (out/'inputs/initialization.txt').open('w') as f:
        f.write(f'{start} {calibration_end} {finish}\n')
        for i,p in enumerate(positions):f.write(f'{i+1} {p[0]:.17g} {p[1]:.17g} {p[2]:.17g}\n')
    ranges.tofile(out/'inputs/ranges.bin')
    for box,arr in arrays.items():
        cal=arr[(arr['stamp_ns']>=start)&(arr['stamp_ns']<calibration_end)]
        cal.tofile(out/f'inputs/imu_{box}_calibration.bin')
        raw=arr[(arr['stamp_ns']>=start)&(arr['stamp_ns']<=finish)]
        raw.tofile(out/f'inputs/imu_{box}_raw.bin')
        idx=((raw['stamp_ns'].astype(np.int64)-start)//5_000_000).astype(np.int64)
        _,begins=np.unique(idx,return_index=True)
        ends=np.r_[begins[1:]-1,len(raw)-1]
        weights=np.r_[np.median(np.diff(raw['stamp_ns'])),np.diff(raw['stamp_ns']).astype(float)]
        durations=np.add.reduceat(weights,begins)
        reduced=np.empty(len(begins),dtype=DTYPE)
        reduced['stamp_ns']=raw['stamp_ns'][ends];reduced['receive_ns']=raw['receive_ns'][ends]
        for key in ['gyro','accel']:
            reduced[key]=np.add.reduceat(raw[key]*weights[:,None],begins,axis=0)/durations[:,None]
        reduced.tofile(out/f'inputs/imu_{box}_200hz.bin')
        summary['imu'][str(box)].update({'common_raw_count':len(raw),'calibration_samples':len(cal),'derived_200hz_count':len(reduced),
            'derived_rate_hz':float((len(reduced)-1)/((int(reduced['stamp_ns'][-1])-int(reduced['stamp_ns'][0]))/1e9))})
    summary['resampling']='5 ms bins, interval-weighted rate means, timestamp of last original sample in bin. This preserves first-order rate integrals over the bins, not full coning/sculling preintegration.'
    summary['event_order']='native experiment sorts derived events by original Header; receive timestamps are retained for SDK delay checks; ROS/DDS transport is not re-executed.'
    summary['input_files']=[{'path':str(p.relative_to(out)),'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in (out/'inputs').glob('*')]
    summary['elapsed_s']=time.time()-started
    (out/'fusion_input_protocol.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
