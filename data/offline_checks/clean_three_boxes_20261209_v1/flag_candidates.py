import csv,json,pathlib
from collections import Counter
import numpy as np
O=pathlib.Path(__file__).parent;R=pathlib.Path(json.loads((O/'config.json').read_text())['root']);B=R/'data/offline_checks/new_three_boxes_20261209_review';C=json.loads((O/'config.json').read_text());uwb_flags=[];imu_flags=[];counts={}
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
DT=np.dtype([('t','<u8'),('received','<u8'),('gyro','<f8',3),('accel','<f8',3)])
for batch in C['batches']:
    counts[batch]={}
    for box in [201,202,203]:
        rows=read(O/batch/f'uwb_own_{box}.csv')
        for dst in sorted(set(x['dst'] for x in rows)):
            rr=[x for x in rows if x['dst']==dst];t=np.array([int(x['header_ns']) for x in rr],np.int64);d=np.array([float(x['distance_m']) for x in rr]);assert np.all(np.diff(t)>=0)
            left=np.searchsorted(t,t-500_000_000);right=np.searchsorted(t,t+500_000_000,side='right')
            for i,x in enumerate(rr):
                lo,hi=int(left[i]),int(right[i])
                if i-lo<3 or hi-i-1<3:continue
                before=d[lo:i];after=d[i+1:hi];mb,ma=float(np.median(before)),float(np.median(after))
                if abs(mb-ma)>1:continue
                neighbors=np.r_[before,after];median=float(np.median(neighbors));mad=float(np.median(abs(neighbors-median)));threshold=max(3.,6*1.4826*mad)
                if abs(d[i]-median)>threshold:uwb_flags.append({'batch':batch,'box':box,**x,'median_neighbors_m':median,'mad_neighbors_m':mad,'threshold_m':threshold,'before_median_m':mb,'after_median_m':ma,'decision':'RETAIN_REVIEW_CANDIDATE'})
        raw=np.memmap(B/batch/f'inputs/imu_{box}_raw_flu.bin',mode='r',dtype=DT);an=np.linalg.norm(raw['accel'],axis=1);gn=np.linalg.norm(raw['gyro'],axis=1);idx=np.flatnonzero((an>5*9.80665)|(gn>3.))
        counts[batch][str(box)]={'accel_norm_over5g':int((an>5*9.80665).sum()),'gyro_norm_over3rad_s':int((gn>3).sum()),'union_rows_retained':len(idx)}
        for i in idx:
            x=raw[i];imu_flags.append({'batch':batch,'box':box,'header_ns':int(x['t']),'record_ns':int(x['received']),'accel_norm_m_s2':float(an[i]),'gyro_norm_rad_s':float(gn[i]),**{f'gyro_{k}':float(v) for k,v in zip('xyz',x['gyro'])},**{f'accel_{k}':float(v) for k,v in zip('xyz',x['accel'])},'decision':'RETAIN_THRESHOLD_FLAG_ONLY'})
        del raw,an,gn
def write(p,fields,rows):
    with p.open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
write(O/'uwb_review_candidates.csv',['batch','box','header_ns','record_ns','src','dst','rolling','distance_m','status_unavailable','median_neighbors_m','mad_neighbors_m','threshold_m','before_median_m','after_median_m','decision'],uwb_flags)
write(O/'imu_threshold_flags.csv',['batch','box','header_ns','record_ns','accel_norm_m_s2','gyro_norm_rad_s','gyro_x','gyro_y','gyro_z','accel_x','accel_y','accel_z','decision'],imu_flags)
(O/'candidate_summary.json').write_text(json.dumps({'uwb_candidate_count':len(uwb_flags),'uwb_by_batch':dict(Counter(x['batch'] for x in uwb_flags)),'uwb_rule':'FLAG ONLY: +/-0.5s positive-range neighbors,>=3 each side; side medians within1m; deviation>max(3m,6*1.4826MAD). This is a descriptive heuristic, not a confirmed fault label.','imu_threshold_flag_count':len(imu_flags),'imu_by_box':counts,'imu_rule':'FLAG ONLY: norm(accel)>5g or norm(gyro)>3rad/s. Thresholds are descriptive, not hardware limits; all IMU rows remain.','auto_deleted_candidate_count':0},ensure_ascii=False,indent=2))
