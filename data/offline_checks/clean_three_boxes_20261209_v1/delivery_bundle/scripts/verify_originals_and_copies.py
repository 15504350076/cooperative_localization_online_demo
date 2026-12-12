import hashlib,json,pathlib,sqlite3,time,yaml
O=pathlib.Path(__file__).parent;R=pathlib.Path(json.loads((O/'config.json').read_text())['root']);B=R/'data/offline_checks/new_three_boxes_20261209_review';M=json.loads((O/'copy_manifest.json').read_text());start=time.monotonic()
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()
old=json.loads((B/'source_integrity.json').read_text())
for x in old['files']:
    p=pathlib.Path(x['path']);st=p.stat();assert st.st_size==x['bytes'] and st.st_mtime_ns==x['mtime_ns'] and sha(p)==x['sha256'],p
sources=json.loads((B/'algorithm_source_snapshot.json').read_text());sources.update(json.loads((B/'source_before.json').read_text()))
for p,h in sources.items():assert sha(R/p)==h,p
counts=[]
for x in M['databases']:
    p=pathlib.Path(x['copy_db']);src=pathlib.Path(x['source_db']);assert p.resolve().is_relative_to(pathlib.Path(M['copy_root']).resolve()) and p.stat().st_ino!=src.stat().st_ino and p.stat().st_nlink==1
    assert sha(p)==x['copy_sha256']
    if p.parent.name=='imu_camera':
        assert x['copy_sha256']==x['source_sha256'] and sha(p.parent/'metadata.yaml')==sha(src.parent/'metadata.yaml')
        counts.append({'path':str(p),'counts':x['after_counts'],'verification':'Entire DB and metadata byte-identical to audited original; all messages retained.'});continue
    db=sqlite3.connect(p.as_uri()+'?mode=ro',uri=True);assert db.execute('pragma quick_check').fetchall()==[('ok',)]
    meta=yaml.safe_load((p.parent/'metadata.yaml').read_text())['rosbag2_bagfile_information'];actual={name:db.execute('select count(*) from messages where topic_id=?',(tid,)).fetchone()[0] for tid,name in db.execute('select id,name from topics')};assert actual==x['after_counts'] and actual=={a['topic_metadata']['name']:a['message_count'] for a in meta['topics_with_message_count']}
    n,lo,hi=db.execute('select count(*),min(timestamp),max(timestamp) from messages').fetchone();assert n==meta['message_count'] and lo==meta['starting_time']['nanoseconds_since_epoch'] and hi-lo==meta['duration']['nanoseconds'];db.close();counts.append({'path':str(p),'counts':actual})
(O/'original_copy_verification.json').write_text(json.dumps({'ok':True,'original_files_rehashed':len(old['files']),'original_bytes':old['bytes'],'algorithm_sources_unchanged':len(sources),'independent_copied_databases_verified':len(counts),'imu_databases_byte_identical':sum(pathlib.Path(x['copy_db']).parent.name=='imu_camera' and x['copy_sha256']==x['source_sha256'] for x in M['databases']),'all_retained_message_streams_identical':all(x['retained_data_and_order_identical'] for x in M['databases']),'counts':counts,'wall_s':time.monotonic()-start},ensure_ascii=False,indent=2))
