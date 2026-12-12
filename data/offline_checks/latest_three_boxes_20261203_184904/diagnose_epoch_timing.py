
import pathlib,json,sqlite3,collections,numpy as np
from cooperative_interfaces.msg import UwbRange
from rclpy.serialization import deserialize_message
root=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
bag=root/'data/field_support_20261202/static_10min_three_groups/第1组/盒201/data/uwb_gnss/uwb_gnss_0.db3'
db=sqlite3.connect(bag.as_uri()+'?mode=ro',uri=True)
tid=db.execute("select id from topics where name='/uwb/range'").fetchone()[0]
epochs=collections.defaultdict(list)
link=collections.defaultdict(list)
for rec,b in db.execute('select timestamp,data from messages where topic_id=? order by id',(tid,)):
 m=deserialize_message(b,UwbRange)
 t=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
 d={'src':int(m.src_id),'dst':int(m.target_id),'t':t,'r':rec,'d':float(m.distance)}
 epochs[int(m.rolling)].append(d);link[(m.src_id,m.target_id)].append(d)
def s(x):
 return dict(zip(['min','p05','median','p95','max'],map(float,np.quantile(x,[0,.05,.5,.95,1]))))
spans=[];closest=[]
for roll,rows in sorted(epochs.items()):
 edges=collections.defaultdict(list)
 for r in rows:edges[tuple(sorted((r['src'],r['dst'])))].append(r)
 if len(edges)!=3:continue
 spans.append((max(r['t'] for r in rows)-min(r['t'] for r in rows))/1e6)
 t=[np.mean([r['t'] for r in edges[e]]) for e in [(1,2),(1,3),(2,3)]]
 closest.append((max(t)-min(t))/1e6)
print(json.dumps({'complete_rolling_epochs':len(spans),'all_directions_span_ms':s(spans),'edge_mean_span_ms':s(closest),'within_10ms_all_directions':sum(x<=10 for x in spans),'first_two_epochs':list(sorted(epochs.items()))[:2],'link_counts':{str(k):len(v) for k,v in link.items()},'record_minus_header_ms':{str(k):s([(r['r']-r['t'])/1e6 for r in v]) for k,v in link.items()}},ensure_ascii=False,indent=2))
