"""Conservative, traceable filtering of independent ROS bag copies only."""
import copy,csv,hashlib,json,math,pathlib,shutil,sqlite3,struct,time
from collections import Counter
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from cooperative_interfaces.msg import GnssPosition,UwbRange

O=pathlib.Path(__file__).parent;R=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo');B=R/'data/offline_checks/new_three_boxes_20261209_review';C=json.loads((B/'config.json').read_text());D=R/'data/processed_copies/20261209_conservative_v1'
assert not D.exists();D.mkdir(parents=True)
integrity={x['path']:x for x in json.loads((B/'source_integrity.json').read_text())['files']};started=time.monotonic();audits=[];flags=[];copies=[];summary={}
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()
def write(p,fields,rows):
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
def stat(a):
    a=np.asarray(a,float);a=a[np.isfinite(a)]
    return {'n':len(a),'mean':float(a.mean()),'median':float(np.median(a)),'min':float(a.min()),'max':float(a.max())} if len(a) else {'n':0}
def timing(t):
    t=np.asarray(t,np.int64);d=np.diff(t)
    return {'count':len(t),'first_ns':int(t[0]),'last_ns':int(t[-1]),'backwards':int((d<0).sum()),'duplicates':int((d==0).sum()),'zero':int((t==0).sum()),'max_gap_s':float(d.max()/1e9) if len(d) else None,'rate_hz':float((len(t)-1)*1e9/(int(t[-1])-int(t[0]))) if len(t)>1 else None}
def digest_rows(rows):
    h=hashlib.sha256();n=0
    for rowid,topic,t,blob in rows:h.update(struct.pack('<qqqQ',rowid,topic,t,len(blob)));h.update(blob);n+=1
    return n,h.hexdigest()
rules={'UWB_NONFINITE_OR_NONPOSITIVE':'distance is not finite or distance<=0; unusable as a physical range.', 'CONFIRMED_65535CM_EVENT':'Only confirmed src2/dst3 rolling15056 Header1796799532094133203 value655.3499755859375; neighboring ranges and GNSS disagree by hundreds of metres. No general100m rejection rule.', 'GNSS_INVALID_FIX_OR_POSITION':'status<0 or nonfinite/out-of-domain latitude/longitude/altitude.','GNSS_COVARIANCE_FLAG_ONLY':'Finite valid position is retained byte-for-byte; nonfinite covariance is flagged and cannot directly supply filter weights.','IMU_POLICY':'All IMU messages retained, timestamps and raw data unchanged; >5g acceleration or >3rad/s gyro events are descriptive flags only.'}
(O/'cleaning_rules.json').write_text(json.dumps(rules,ensure_ascii=False,indent=2))
for batch,boxes in C['batches'].items():
    out=O/batch;out.mkdir();Q=json.loads((B/batch/'quality_summary.json').read_text());Q['method']='IMU statistics reused only after exact copied DB SHA match; UWB/GNSS decoded from independent cleaned bag copies.'
    batch_counts=Counter()
    for boxstr,dirname in boxes.items():
        box=int(boxstr);src=R/'data'/dirname;dst=D/batch/('box'+boxstr);dst.mkdir(parents=True);own=box-200;uwb=[];gnss=[];box_records=[]
        for group in ['imu_camera','uwb_gnss']:
            source=next((src/group).glob('*.db3'));target=dst/group/source.name;target.parent.mkdir();assert not list(source.parent.glob('*.db3-wal')) and not list(source.parent.glob('*.db3-journal'))
            before=source.stat();expected=integrity[str(source)];assert before.st_size==expected['bytes'] and before.st_mtime_ns==expected['mtime_ns']
            shutil.copy2(source,target);assert target.stat().st_ino!=source.stat().st_ino;assert sha(target)==expected['sha256']
            msrc=source.parent/'metadata.yaml';meta=copy.deepcopy(yaml.safe_load(msrc.read_text()));removed=[];db=sqlite3.connect(source.as_uri()+'?mode=ro',uri=True);topics={tid:(name,typ) for tid,name,typ in db.execute('select id,name,type from topics')}
            before_counts={name:db.execute('select count(*) from messages where topic_id=?',(tid,)).fetchone()[0] for tid,(name,typ) in topics.items()}
            if group=='uwb_gnss':
                for rowid,tid,received,blob in db.execute('select id,topic_id,timestamp,data from messages order by id'):
                    topic,typ=topics[tid];m=deserialize_message(blob,UwbRange if topic=='/uwb/range' else GnssPosition);t=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec);reason=None
                    detail={}
                    if topic=='/uwb/range':
                        d=float(m.distance);detail={'src':int(m.src_id),'dst':int(m.target_id),'rolling':int(m.rolling),'distance_m':d}
                        if not math.isfinite(d) or d<=0:reason='UWB_NONFINITE_OR_NONPOSITIVE'
                        elif t==1796799532094133203 and m.src_id==2 and m.target_id==3 and m.rolling==15056:
                            assert d==655.3499755859375;reason='CONFIRMED_65535CM_EVENT'
                        if reason is None:uwb.append({'header_ns':t,'record_ns':received,**detail,'status_unavailable':''})
                    else:
                        lat,lon,alt=float(m.latitude),float(m.longitude),float(m.altitude);cov=list(map(float,m.position_covariance));detail={'node_id':int(m.node_id),'status':int(m.status),'lat':lat,'lon':lon,'alt':alt}
                        if m.status<0 or not all(map(math.isfinite,[lat,lon,alt])) or not -90<=lat<=90 or not -180<=lon<=180:reason='GNSS_INVALID_FIX_OR_POSITION'
                        elif not all(map(math.isfinite,cov)):
                            flags.append({'batch':batch,'receiver':box,'source_db':str(source),'copy_db':str(target),'source_row_id':rowid,'topic':topic,'header_ns':t,'record_ns':received,'reason':'GNSS_COVARIANCE_NONFINITE_RETAINED','serialized_sha256':hashlib.sha256(blob).hexdigest(),'details':json.dumps({**detail,'covariance':[v if math.isfinite(v) else None for v in cov]})})
                        if reason is None and m.node_id==own:gnss.append({'header_ns':t,'record_ns':received,**detail,'cov_type':int(m.position_covariance_type),'cov_e':cov[0],'cov_n':cov[4],'cov_u':cov[8]})
                    if reason:
                        removed.append(rowid);batch_counts[reason]+=1;audits.append({'batch':batch,'receiver':box,'source_db':str(source),'copy_db':str(target),'source_row_id':rowid,'topic':topic,'header_ns':t,'record_ns':received,'reason':reason,'serialized_sha256':hashlib.sha256(blob).hexdigest(),'serialized_hex':blob.hex(),'details':json.dumps({k:v if not isinstance(v,float) or math.isfinite(v) else None for k,v in detail.items()})})
            if removed:
                rw=sqlite3.connect(target);rw.executemany('delete from messages where id=?',[(i,) for i in removed]);rw.commit();rw.close()
            dest=sqlite3.connect(target.as_uri()+'?mode=ro',uri=True);assert dest.execute('pragma quick_check').fetchall()==[('ok',)]
            after_counts={name:dest.execute('select count(*) from messages where topic_id=?',(tid,)).fetchone()[0] for tid,(name,typ) in topics.items()}
            if group=='imu_camera':
                assert not removed and sha(target)==expected['sha256'];same=True;stream_digest=None
            else:
                removed_set=set(removed);s1=digest_rows(x for x in db.execute('select id,topic_id,timestamp,data from messages order by id') if x[0] not in removed_set);s2=digest_rows(dest.execute('select id,topic_id,timestamp,data from messages order by id'));assert s1==s2;same=True;stream_digest=s1[1]
            info=meta['rosbag2_bagfile_information'];count,first,last=dest.execute('select count(*),min(timestamp),max(timestamp) from messages').fetchone();info['message_count']=count;info['starting_time']={'nanoseconds_since_epoch':first};info['duration']={'nanoseconds':last-first}
            for topic in info['topics_with_message_count']:topic['message_count']=after_counts[topic['topic_metadata']['name']]
            for file in info.get('files',[]):file.update(message_count=count,starting_time={'nanoseconds_since_epoch':first},duration={'nanoseconds':last-first})
            if removed:(target.parent/'metadata.yaml').write_text(yaml.safe_dump(meta,allow_unicode=True,sort_keys=False))
            else:shutil.copy2(msrc,target.parent/'metadata.yaml')
            record={'batch':batch,'box':box,'source_db':str(source),'copy_db':str(target),'source_sha256':expected['sha256'],'copy_sha256':sha(target),'before_counts':before_counts,'after_counts':after_counts,'deleted_rows':len(removed),'quick_check':'ok','retained_data_and_order_identical':same,'retained_stream_sha256':stream_digest,'separate_inode':True}
            copies.append(record);box_records.append(record);dest.close();db.close();(O/'copy_progress.json').write_text(json.dumps({'batch':batch,'box':box,'group':group,'databases':len(copies),'removed_instances':len(audits),'elapsed_s':time.monotonic()-started}))
        uf=['header_ns','record_ns','src','dst','rolling','distance_m','status_unavailable'];gf=['header_ns','record_ns','node_id','status','lat','lon','alt','cov_type','cov_e','cov_n','cov_u'];ownu=[x for x in uwb if x['src']==own]
        write(out/f'uwb_shared_{box}.csv',uf,uwb);write(out/f'uwb_own_{box}.csv',uf,ownu);write(out/f'gnss_{box}.csv',gf,gnss)
        q=Q['boxes'][boxstr];q['source']=str(dst);q['streams']['gnss']=timing([x['header_ns'] for x in gnss]);q['gnss'].update(count=len(gnss),status_counts=dict(Counter(x['status'] for x in gnss)),finite_position_count=len(gnss),all_lat_exact_float32=True,all_lon_exact_float32=True);q['own_uwb_count']=len(ownu);q['shared_uwb_count']=len(uwb);q['uwb']={}
        for to in sorted(set(x['dst'] for x in ownu)):
            rr=[x for x in ownu if x['dst']==to];q['uwb'][str(to)]={'timing':timing([x['header_ns'] for x in rr]),'distance':stat([x['distance_m'] for x in rr]),'nonpositive':0,'status_field_available':False}
        for name in [f'imu_{box}_gaps.csv',f'imu_{box}_segments.csv',f'imu_{box}_seconds.csv']:shutil.copy2(B/batch/name,out/name)
        (dst/'processing_record.json').write_text(json.dumps({'rules':rules,'databases':box_records,'source_reports':'Original collection reports remain in original directories and do not describe this processed copy.'},ensure_ascii=False,indent=2))
    Q['wall_s']=time.monotonic()-started;(out/'quality_summary.json').write_text(json.dumps(Q,ensure_ascii=False,indent=2,allow_nan=False));summary[batch]=dict(batch_counts)
fields=['batch','receiver','source_db','copy_db','source_row_id','topic','header_ns','record_ns','reason','serialized_sha256','serialized_hex','details'];write(O/'removed_messages.csv',fields,audits);write(O/'retained_gnss_flags.csv',[k for k in fields if k!='serialized_hex'],flags)
(O/'copy_manifest.json').write_text(json.dumps({'copy_root':str(D),'databases':copies,'rules':rules,'summary_by_batch':summary,'deleted_message_instances':len(audits),'unique_deleted_events':len(set((x['topic'],x['header_ns'],x['serialized_sha256']) for x in audits)),'retained_covariance_flag_instances':len(flags),'unique_covariance_flag_events':len(set((x['topic'],x['header_ns'],x['serialized_sha256']) for x in flags))},ensure_ascii=False,indent=2))
config={'root':str(R),'output':str(O),'copy_root':str(D),'batches':{b:{box:str(D/b/('box'+box)) for box in boxes} for b,boxes in C['batches'].items()}};(O/'config.json').write_text(json.dumps(config,ensure_ascii=False,indent=2));(O/'copy_complete.json').write_text(json.dumps({'ok':True,'wall_s':time.monotonic()-started,'databases':len(copies),'removed_instances':len(audits),'retained_covariance_flag_instances':len(flags)},indent=2))
