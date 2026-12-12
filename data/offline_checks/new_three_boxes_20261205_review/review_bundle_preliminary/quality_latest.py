#!/usr/bin/env python3
"""Read-only audit of the explicitly selected 2026-12-05 three-box recordings."""
import csv
import hashlib
import json
import sqlite3
import struct
import sys
import time
from collections import Counter
from pathlib import Path
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from cooperative_interfaces.msg import UwbRange, GnssPosition

ROOT=Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
OUT=Path(sys.argv[1]);(OUT/'inputs').mkdir(exist_ok=False)
PRIOR=ROOT/'data/offline_checks/latest_three_boxes_20261203_184904'
sys.path.insert(0,str(PRIOR));from quality_recheck import imu_values
BOXES={201:'preflight_box201_20261205_030335_231897',202:'preflight_box202_20261205_030335_363522',203:'preflight_box203_20261205_030335_799572'}
DT=np.dtype([('t','<u8'),('received','<u8'),('gyro','<f8',3),('accel','<f8',3)])
began=time.monotonic();result={'boxes':{},'db_checks':{},'imu_input_policy':'only gyro, specific force, Header time; recorded FRD -> FLU diag(1,-1,-1); AHRS fields excluded'}
def stamp(msg):return int(msg.header.stamp.sec)*1_000_000_000+int(msg.header.stamp.nanosec)
def stats(x):
    a=np.asarray(x,float);a=a[np.isfinite(a)]
    return {'n':int(len(a)),'mean':float(a.mean()),'std':float(a.std()),'min':float(a.min()),'p05':float(np.quantile(a,.05)),'median':float(np.median(a)),'p95':float(np.quantile(a,.95)),'p99':float(np.quantile(a,.99)),'max':float(a.max())} if len(a) else {'n':0}
def timing(t):
    t=np.asarray(t,np.int64);d=np.diff(t)
    return {'count':len(t),'first_ns':int(t[0]),'last_ns':int(t[-1]),'backwards':int((d<0).sum()),'duplicates':int((d==0).sum()),'zero':int((t==0).sum()),'max_gap_s':float(d.max()/1e9) if len(d) else None,'gaps_over_20ms':int((d>20_000_000).sum()),'gaps_over_100ms':int((d>100_000_000).sum()),'rate_hz':float((len(t)-1)/((int(t[-1])-int(t[0]))/1e9)) if len(t)>1 and t[-1]>t[0] else None}
def write(name,fields,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(fields);w.writerows(rows)
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()
manifest=json.loads((ROOT/'data/field_support_20261205/cleanup_201_20261205/12月5日三盒新包本机核验.json').read_text())
integrity=[]
for entry in manifest['files']:
    for rel,expected in entry['remote_hashes'].items():
        p=Path(entry['local_dir'])/rel;actual=sha(p)
        integrity.append({'path':str(p),'bytes':p.stat().st_size,'mtime_ns':p.stat().st_mtime_ns,'expected':expected,'sha256':actual,'match':actual==expected})
assert all(x['match'] for x in integrity)
(OUT/'source_integrity.json').write_text(json.dumps({'files':integrity,'all_matched':True,'count':len(integrity),'bytes':sum(x['bytes'] for x in integrity)},indent=2,ensure_ascii=False))
for box,name in BOXES.items():
    folder=ROOT/'data'/name;own=box-200;v={'source':str(folder),'streams':{}}
    for group in ['imu_camera','uwb_gnss']:
        path=next((folder/group).glob('*.db3'))
        db=sqlite3.connect(path.as_uri()+'?mode=ro',uri=True)
        topics={name:(int(tid),typ) for tid,name,typ in db.execute('select id,name,type from topics')}
        counts={name:db.execute('select count(*) from messages where topic_id=?',(tid,)).fetchone()[0] for name,(tid,typ) in topics.items()}
        check=db.execute('pragma quick_check').fetchall();assert check==[('ok',)],(path,check)
        meta=yaml.safe_load((folder/group/'metadata.yaml').read_text())['rosbag2_bagfile_information']
        indexed={x['topic_metadata']['name']:x['message_count'] for x in meta['topics_with_message_count']}
        assert counts==indexed,(counts,indexed)
        result['db_checks'][str(path)]={'quick_check':'ok','counts':counts,'metadata_counts_match':True}
        if group=='imu_camera':
            tid=topics['/imu/raw'][0];count=counts['/imu/raw'];a=np.empty(count,dtype=DT)
            selected=set(np.linspace(0,count-1,76,dtype=int));frames=Counter();invalid_headers=0
            for i,(receive,blob) in enumerate(db.execute('select timestamp,data from messages where topic_id=? order by id',(tid,))):
                t,frame,g,ac=imu_values(blob)
                a[i]=(t,receive,g,ac);frames[frame]+=1
                sec,nano=struct.unpack_from('<iI',blob,4)
                invalid_headers+=int(nano>=1_000_000_000 or sec<0)
                if i in selected:
                    m=deserialize_message(blob,Imu)
                    assert t==stamp(m) and frame==m.header.frame_id
                    assert tuple(g)==(m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z)
                    assert tuple(ac)==(m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z)
                if i%500000==0:(OUT/'quality_progress.json').write_text(json.dumps({'box':box,'imu_rows':i,'elapsed_s':time.monotonic()-began}))
            a['gyro']*=np.array([1,-1,-1]);a['accel']*=np.array([1,-1,-1]);a.tofile(OUT/f'inputs/imu_{box}_raw_flu.bin')
            t=a['t'].astype(np.int64);delta=np.diff(t);v['streams']['imu']=timing(t)
            v['imu']={'frames':dict(frames),'invalid_headers':invalid_headers,'official_decoder_matches':len(selected),'all_raw_values_finite':bool(np.isfinite(a['gyro']).all() and np.isfinite(a['accel']).all()),'accel_norm':stats(np.linalg.norm(a['accel'],axis=1)),'gyro_norm':stats(np.linalg.norm(a['gyro'],axis=1))}
            gaps=np.flatnonzero((delta>20_000_000)|(delta<=0))
            write(f'imu_{box}_gaps.csv',['after_index','previous_header_ns','next_header_ns','header_gap_ms','record_gap_ms'],[[int(i+1),int(t[i]),int(t[i+1]),float(delta[i]/1e6),(int(a['received'][i+1])-int(a['received'][i]))/1e6] for i in gaps])
            cuts=np.r_[0,np.flatnonzero((delta>100_000_000)|(delta<=0))+1,len(t)]
            segments=[[int(k),int(t[lo]),int(t[hi-1]),float((int(t[hi-1])-int(t[lo]))/1e9),int(hi-lo)] for k,(lo,hi) in enumerate(zip(cuts[:-1],cuts[1:]))]
            write(f'imu_{box}_segments.csv',['segment','start_ns','end_ns','span_s','count'],segments)
            v['imu']['continuous_segments_count']=len(segments);v['imu']['longest_continuous_span_s']=max(x[3] for x in segments)
            seconds=t//1_000_000_000;u,inv=np.unique(seconds,return_inverse=True);n=np.bincount(inv)
            an=np.linalg.norm(a['accel'],axis=1);gn=np.linalg.norm(a['gyro'],axis=1)
            cols=[u,n,np.bincount(inv,weights=an)/n,np.bincount(inv,weights=gn)/n]
            fields=['header_second','count','accel_norm_mean','gyro_norm_mean']
            for key in ['gyro','accel']:
                for j,axis in enumerate('xyz'):
                    x=a[key][:,j];mean=np.bincount(inv,weights=x)/n;sd=np.sqrt(np.maximum(0,np.bincount(inv,weights=x*x)/n-mean*mean))
                    cols.extend([mean,sd]);fields.extend([f'{key}_{axis}_mean',f'{key}_{axis}_std'])
            write(f'imu_{box}_seconds.csv',fields,zip(*cols));del a
        else:
            gs=[];us=[];gfields=['header_ns','record_ns','node_id','status','lat','lon','alt','cov_type','cov_e','cov_n','cov_u'];ufields=['header_ns','record_ns','src','dst','rolling','distance_m','status']
            for topic,(tid,typ) in topics.items():
                for receive,blob in db.execute('select timestamp,data from messages where topic_id=? order by id',(tid,)):
                    if topic=='/gnss/fix':
                        m=deserialize_message(blob,GnssPosition)
                        if int(m.node_id)==own:gs.append([stamp(m),receive,int(m.node_id),int(m.status),float(m.latitude),float(m.longitude),float(m.altitude),int(m.position_covariance_type),float(m.position_covariance[0]),float(m.position_covariance[4]),float(m.position_covariance[8])])
                    elif topic=='/uwb/range':
                        m=deserialize_message(blob,UwbRange);us.append([stamp(m),receive,int(m.src_id),int(m.target_id),int(m.rolling),float(m.distance),int(getattr(m,'status',0))])
            write(f'gnss_{box}.csv',gfields,gs);write(f'uwb_shared_{box}.csv',ufields,us)
            own_u=[x for x in us if x[2]==own];write(f'uwb_own_{box}.csv',ufields,own_u)
            v['streams']['gnss']=timing([x[0] for x in gs]);g=np.asarray(gs,float);v['gnss']={'count':len(gs),'status_counts':dict(Counter(x[3] for x in gs)),'finite_position_count':int(np.isfinite(g[:,4:7]).all(axis=1).sum()),'all_lat_exact_float32':bool(np.all(g[:,4]==g[:,4].astype(np.float32).astype(float))),'all_lon_exact_float32':bool(np.all(g[:,5]==g[:,5].astype(np.float32).astype(float))),'cov_e':stats(g[:,8]),'cov_n':stats(g[:,9]),'cov_u':stats(g[:,10])}
            v['uwb']={}
            for target in sorted(set(x[3] for x in own_u)):
                rows=[x for x in own_u if x[3]==target];dist=np.asarray([x[5] for x in rows])
                v['uwb'][str(target)]={'timing':timing([x[0] for x in rows]),'distance':stats(dist),'nonpositive':int((dist<=0).sum()),'status_counts':dict(Counter(x[6] for x in rows))}
            v['shared_uwb_count']=len(us);v['own_uwb_count']=len(own_u)
        db.close()
    result['boxes'][str(box)]=v
    (OUT/'quality_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))
    print('completed box',box,'elapsed',round(time.monotonic()-began,2),flush=True)
result['wall_s']=time.monotonic()-began
(OUT/'quality_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))
print('DONE',result['wall_s'],flush=True)
