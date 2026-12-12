import csv,json,pathlib,sqlite3
from collections import Counter
import numpy as np
from rclpy.serialization import deserialize_message
from cooperative_interfaces.msg import UwbRange

O=pathlib.Path(__file__).parent;C=json.loads((O/'config.json').read_text());R=pathlib.Path(C['root'])
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def st(a):
    a=np.asarray(a,float)
    return {'n':len(a),'mean':float(a.mean()),'rms':float(np.sqrt(np.mean(a*a))),'abs_p95':float(np.quantile(abs(a),.95)),'max_abs':float(abs(a).max())} if len(a) else {'n':0}
result={};raw_large=[]
for batch,boxes in C['batches'].items():
    b=O/batch;S=json.loads((b/'evaluation_summary.json').read_text());Q=json.loads((b/'quality_summary.json').read_text())
    v={'gnss_precision':{},'ranges':{},'consistent_distance_sensitivity':{},'large_measurements_raw_decode':[]}
    for box in [201,202,203]:
        g=read(b/f'gnss_{box}.csv');llh=np.array([[float(x[k]) for k in ['lat','lon','alt']] for x in g]);enu=read(b/f'gnss_{box}_enu.csv');u=np.array([float(x['up_m']) for x in enu])
        finite=np.isfinite(llh).all(axis=1);valid_llh=llh[finite]
        v['gnss_precision'][str(box)]={'status':dict(Counter(x['status'] for x in g)),'cov_type':dict(Counter(x['cov_type'] for x in g)),'finite_position_count':int(finite.sum()),'lla_exact_float32_valid':bool(np.all(valid_llh==valid_llh.astype(np.float32).astype(float))),'height_extent_m':float(np.ptp(u)),'cov_median_m2':{k:float(np.median([float(x[k]) for x in g if np.isfinite(float(x[k]))])) for k in ['cov_e','cov_n','cov_u']},'cov_nonfinite_count':{k:sum(not np.isfinite(float(x[k])) for x in g) for k in ['cov_e','cov_n','cov_u']}}
        rows=read(b/f'uwb_shared_{box}.csv');positive=[float(x['distance_m']) for x in rows if np.isfinite(float(x['distance_m'])) and float(x['distance_m'])>0]
        v['ranges'][str(box)]={'count':len(rows),'directions':dict(Counter(x['src']+x['dst'] for x in rows)),'nonfinite':sum(not np.isfinite(float(x['distance_m'])) for x in rows),'nonpositive':sum(float(x['distance_m'])<=0 for x in rows),'over100m':sum(float(x['distance_m'])>100 for x in rows),'max_positive_m':max(positive) if positive else None}
        for x in rows:
            if float(x['distance_m'])>100:raw_large.append({'batch':batch,'receiver':box,**x})
        if any(float(x['distance_m'])>100 for x in rows):
            p=next((R/'data'/boxes[str(box)]/'uwb_gnss').glob('*.db3'));db=sqlite3.connect(p.as_uri()+'?mode=ro',uri=True);tid=db.execute("select id from topics where name='/uwb/range'").fetchone()[0]
            for rowid,record,blob in db.execute('select id,timestamp,data from messages where topic_id=? order by id',(tid,)):
                m=deserialize_message(blob,UwbRange)
                if float(m.distance)>100:v['large_measurements_raw_decode'].append({'receiver':box,'db_path':str(p),'row_id':rowid,'header_ns':int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec),'record_ns':record,'src':int(m.src_id),'dst':int(m.target_id),'rolling':int(m.rolling),'distance_m':float(m.distance),'serialized_hex':blob.hex()})
            db.close()
    rows=read(b/'uwb_gnss_consistency.csv')
    for link in ['12','13','21','23','31','32']:
        d=[x for x in rows if x['src']+x['dst']==link]
        v['consistent_distance_sensitivity'][link]={'all_slant':st([float(x['slant_difference_m']) for x in d]),'all_horizontal':st([float(x['uwb_m'])-float(x['gnss_horizontal_m']) for x in d]),'uwb_under100m_slant':st([float(x['slant_difference_m']) for x in d if float(x['uwb_m'])<100]),'excluded_100m_or_above':sum(float(x['uwb_m'])>=100 for x in d),'note':'100m is an explicitly labeled sensitivity calculation only; all raw values and primary RMS are retained; horizontal comparison omits height.'}
    result[batch]=v
(O/'supplement_quality.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))
with (O/'raw_uwb_over100m.csv').open('w',encoding='utf-8-sig',newline='') as f:
    fields=['batch','receiver','header_ns','record_ns','src','dst','rolling','distance_m','status_unavailable'];w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(raw_large)
print(json.dumps(result,ensure_ascii=False))
