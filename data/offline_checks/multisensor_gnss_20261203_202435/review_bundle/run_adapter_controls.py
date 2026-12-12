#!/usr/bin/env python3
"""Reproduce bounded adapter controls; ideal data are never field performance."""
import argparse
import csv
import json
import subprocess
from pathlib import Path
import numpy as np

DT=np.dtype([('t','<u8'),('recv','<u8'),('g','<f8',3),('a','<f8',3)])
RT=np.dtype([('t','<u8'),('recv','<u8'),('src','<u4'),('dst','<u4'),('rolling','<u4'),('reserved','<u4'),('distance','<f8')])
p=argparse.ArgumentParser();p.add_argument('output',type=Path);p.add_argument('--collect-only',action='store_true');args=p.parse_args()
out=args.output.resolve()
protocol=json.loads((out/'fusion_input_protocol.json').read_text())
seed=np.asarray(protocol['uwb_seed']['position_m'])
if not args.collect_only:
    for name,constant in [('ideal_stationary_adapter_control',False),('ideal_constant_range_control',True)]:
        target=out/name
        (target/'inputs').mkdir(parents=True,exist_ok=False)
        for f in ['initialization.txt']+[f'imu_{b}_calibration.bin' for b in [201,202,203]]:
            (target/'inputs'/f).symlink_to((out/'inputs'/f).resolve())
        for b in [201,202,203]:
            cal=np.fromfile(out/f'inputs/imu_{b}_calibration.bin',dtype=DT)
            rows=np.fromfile(out/f'inputs/imu_{b}_aligned200.bin',dtype=DT)
            rows=rows[rows['t']<rows['t'][0]+42_000_000_000].copy()
            force=cal['a'].mean(0);force*=9.80665/np.linalg.norm(force)
            rows['g']=cal['g'].mean(0);rows['a']=force
            rows.tofile(target/f'inputs/imu_{b}_aligned200.bin')
        ranges=np.fromfile(out/'inputs/ranges.bin',dtype=RT)
        if constant:
            for j in range(3):
                for k in range(3):
                    ranges['distance'][(ranges['src']==j+1)&(ranges['dst']==k+1)]=np.linalg.norm(seed[j]-seed[k])
        ranges.tofile(target/'inputs/ranges.bin')
        subprocess.run([str(out/'replay_imu_uwb_final'),str(target),'aligned200','30','nominal'],check=True)
    for rate in ['raw','aligned200']:
        subprocess.run([str(out/'replay_imu_uwb_final'),str(out),rate,'30','nominal'],check=True)

results={}
for name,path in [
    ('raw',out/'fusion_raw_nominal_30s'),
    ('aligned',out/'fusion_aligned200_nominal_30s'),
    ('ideal',out/'ideal_stationary_adapter_control/fusion_aligned200_nominal_30s'),
    ('ideal_imu_constant_ranges',out/'ideal_constant_range_control/fusion_aligned200_nominal_30s')]:
    with (path/'state_records.csv').open() as f:rows=list(csv.DictReader(f))
    x=np.array([[float(r[k]) for k in ['fused_abs_x_m','fused_abs_y_m','fused_abs_z_m']] for r in rows]).reshape(-1,3,3)
    ins=np.array([[float(r[k]) for k in ['ins_x_m','ins_y_m','ins_z_m']] for r in rows]).reshape(-1,3,3)
    dist=np.array([np.linalg.norm(x[:,j]-x[:,k],axis=1) for j,k in [(0,1),(0,2),(1,2)]]).T
    assert np.isfinite(x).all()
    results[name]={'summary':json.loads((path/'summary.json').read_text()),'final_distance_m':dist[-1].tolist(),
        'max_distance_m':dist.max(0).tolist(),'max_position_change_m':float(np.linalg.norm(x-seed,axis=2).max()),
        'ins_final_relative_xyz_m':(ins[-1,1:]-ins[-1,0]).tolist()}
from scipy.spatial.transform import Rotation
checks={}
with (out/'fusion_aligned200_nominal_full/initialization.csv').open() as f:
    for row in csv.DictReader(f):
        b=200+int(row['node']);raw=np.fromfile(out/f'inputs/imu_{b}_calibration.bin',dtype=DT)
        q=np.array([float(row[k]) for k in ['qx','qy','qz','qw']])
        checks[b]={'rotated_mean_specific_force':Rotation.from_quat(q).apply(raw['a'].mean(0)).tolist(),
            'gyro_bias_max_abs_difference':float(np.max(np.abs(raw['g'].mean(0)-[float(row[k]) for k in ['bgx','bgy','bgz']])))}
results['initialization_independent_rotation_check']=checks
(out/'adapter_controls_results.json').write_text(json.dumps(results,indent=2,allow_nan=False))
print(json.dumps({'controls':list(results),'constant_control_max_motion_m':results['ideal_imu_constant_ranges']['max_position_change_m']}))
