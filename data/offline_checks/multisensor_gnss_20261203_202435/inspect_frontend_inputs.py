
import pathlib,json,sqlite3
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
root=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
group=root/'data/field_support_20261202/static_10min_three_groups/第1组'
out={}
for box in [201,202,203]:
 out[str(box)]={}
 for part in ['livox','imu_camera']:
  p=group/f'盒{box}/data/{part}/{part}_0.db3';db=sqlite3.connect(p.as_uri()+'?mode=ro',uri=True)
  topics=db.execute('select id,name,type from topics').fetchall()
  out[str(box)][part+'_topics']=topics
  if part=='livox':
   tid,_,kind=next(t for t in topics if t[1]=='/livox/lidar')
   blob=db.execute('select data from messages where topic_id=? order by id limit 1',(tid,)).fetchone()[0]
   if kind=='sensor_msgs/msg/PointCloud2':
    m=deserialize_message(blob,PointCloud2)
    out[str(box)]['pointcloud_sample']={'frame':m.header.frame_id,'width':int(m.width),'height':int(m.height),'point_step':int(m.point_step),'fields':[{'name':f.name,'offset':int(f.offset),'datatype':int(f.datatype),'count':int(f.count)} for f in m.fields]}
  db.close()
print(json.dumps(out,ensure_ascii=False,indent=2))
