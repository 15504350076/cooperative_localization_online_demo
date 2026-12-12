#!/usr/bin/env python3
"""Integrate piecewise-linear instantaneous inputs onto a common 5 ms grid."""
import json
from pathlib import Path
import sys
import hashlib
import numpy as np

out=Path(sys.argv[1])
dtype=np.dtype([('stamp_ns','<u8'),('receive_ns','<u8'),('gyro','<f8',(3,)),('accel','<f8',(3,))])
protocol=json.loads((out/'fusion_input_protocol.json').read_text())
start=protocol['common_start_ns'];finish=protocol['common_end_ns']
edges=np.arange(start,finish+1,5_000_000,dtype=np.int64)
reference_t=(edges-start)/1e9
audit={}
for box in [201,202,203]:
    raw=np.fromfile(out/f'inputs/imu_{box}_raw.bin',dtype=dtype)
    t=(raw['stamp_ns'].astype(np.int64)-start)/1e9
    # The common beginning can precede this file's first retained sample by <1 ms.
    # Boundary values are held constant only over that boundary fraction.
    result=np.zeros(len(edges)-1,dtype=dtype)
    result['stamp_ns']=edges[1:]
    result['receive_ns']=edges[1:]
    errors={}
    for key in ['gyro','accel']:
        means=[]
        for axis in range(3):
            v=raw[key][:,axis]
            times=np.r_[reference_t[0],t,reference_t[-1]]
            values=np.r_[v[0],v,v[-1]]
            keep=np.r_[True,np.diff(times)>0]
            times,values=times[keep],values[keep]
            cumulative=np.r_[0.,np.cumsum(.5*(values[1:]+values[:-1])*np.diff(times))]
            idx=np.searchsorted(times,reference_t,side='right')-1
            idx=np.clip(idx,0,len(times)-2)
            dt=reference_t-times[idx]
            slopes=(values[idx+1]-values[idx])/(times[idx+1]-times[idx])
            integrals=cumulative[idx]+values[idx]*dt+.5*slopes*dt*dt
            delta=np.diff(integrals)
            means.append(delta/.005)
            errors[f'{key}_{axis}']=float(abs(np.sum(delta)-(integrals[-1]-integrals[0])))
        result[key]=np.array(means).T
    path=out/f'inputs/imu_{box}_aligned200.bin';result.tofile(path)
    audit[str(box)]={'count':len(result),'first_ns':int(result['stamp_ns'][0]),'last_ns':int(result['stamp_ns'][-1]),
       'integral_sum_roundoff':errors,'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
protocol['aligned200']={'method':'piecewise-linear integration over identical 5 ms windows; averaged gyro/specific-force rates at common window endpoints',
    'equivalence_limit':'preserves the integrated rate per bin; does not include full coning/sculling preintegration',
    'packet_receive_policy':'SDK experiments set receive_timestamp_ns equal to the derived measurement time (ideal zero transport delay), excluding transport/QoS from this estimator-only test',
    'boxes':audit}
protocol['event_order']='SDK experiment uses measurement-time ordering. Original received times remain in the raw input binary; this run models zero transport delay and does not test ROS/DDS.'
(out/'fusion_input_protocol.json').write_text(json.dumps(protocol,ensure_ascii=False,indent=2))
print(json.dumps(protocol['aligned200'],ensure_ascii=False,indent=2))
