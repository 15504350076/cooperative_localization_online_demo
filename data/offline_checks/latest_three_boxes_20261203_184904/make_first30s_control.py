
import pathlib,sqlite3,json,rosbag2_py,gc
root=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
out=pathlib.Path(__file__).parent
p=root/'data/field_support_20261202/static_10min_three_groups/第1组/盒201/data/uwb_gnss/uwb_gnss_0.db3'
db=sqlite3.connect(p.as_uri()+'?mode=ro',uri=True)
tid,kind,qos=db.execute("select id,type,offered_qos_profiles from topics where name='/uwb/range'").fetchone()
start=db.execute('select min(timestamp) from messages where topic_id=?',(tid,)).fetchone()[0]
dest=out/'reference201_first30s'
writer=rosbag2_py.SequentialWriter()
writer.open(rosbag2_py.StorageOptions(uri=str(dest),storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
writer.create_topic(rosbag2_py.TopicMetadata(name='/uwb/range',type=kind,serialization_format='cdr',offered_qos_profiles=qos))
n=0
for rec,blob in db.execute('select timestamp,data from messages where topic_id=? and timestamp<=? order by timestamp,id',(tid,start+30000000000)):
 writer.write('/uwb/range',blob,rec);n+=1
del writer;gc.collect();db.close()
(out/'first30s_protocol.json').write_text(json.dumps({'source':str(p),'start_record_ns':start,'duration_limit_s':30,'messages':n,'header_and_payload_unchanged':True,'destination':str(dest)},ensure_ascii=False,indent=2))
print(json.dumps({'messages':n,'destination':str(dest)}))
