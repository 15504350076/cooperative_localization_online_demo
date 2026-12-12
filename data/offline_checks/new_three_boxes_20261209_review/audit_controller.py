import hashlib,json,pathlib,sqlite3,subprocess,time,yaml

O=pathlib.Path(__file__).parent
C=json.loads((O/'config.json').read_text());R=pathlib.Path(C['root'])
started=time.monotonic()
rawdirs=sorted(p for p in (R/'data').iterdir() if '20261209' in p.name and p.name.startswith(('preflight_box','formal_start_box')))
manifest=[];inventory=[]
for p in rawdirs:
    for q in sorted(p.rglob('*')):
        if not q.is_file():continue
        before=q.stat();h=hashlib.sha256()
        with q.open('rb') as f:
            for block in iter(lambda:f.read(4*1024*1024),b''):h.update(block)
        after=q.stat();assert (before.st_size,before.st_mtime_ns)==(after.st_size,after.st_mtime_ns)
        manifest.append({'path':str(q),'bytes':after.st_size,'mtime_ns':after.st_mtime_ns,'sha256':h.hexdigest()})
    if not p.name.startswith('preflight'):continue
    record=p/'检查结果.json';reported=json.loads(record.read_text()) if record.exists() else {}
    row={'directory':str(p),'reported_return_codes':reported.get('return_codes'),'reported_missing_topics':reported.get('missing_topics'),'databases':[]}
    for q in sorted(p.rglob('*.db3')):
        assert not any(q.parent.glob('*.db3-wal')) and not any(q.parent.glob('*.db3-journal')),q
        db=sqlite3.connect(q.as_uri()+'?mode=ro',uri=True)
        check=db.execute('pragma quick_check').fetchall();assert check==[('ok',)],(q,check)
        topics={name:(tid,typ) for tid,name,typ in db.execute('select id,name,type from topics')}
        counts={name:db.execute('select count(*) from messages where topic_id=?',(tid,)).fetchone()[0] for name,(tid,typ) in topics.items()}
        meta=q.parent/'metadata.yaml';match=None
        if meta.exists():
            m=yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
            indexed={x['topic_metadata']['name']:x['message_count'] for x in m['topics_with_message_count']}
            match=counts==indexed;assert match,(q,counts,indexed)
        row['databases'].append({'path':str(q),'quick_check':'ok','counts':counts,'types':{k:v[1] for k,v in topics.items()},'metadata_present':meta.exists(),'metadata_counts_match':match})
        db.close()
    inventory.append(row)
    (O/'audit_progress.json').write_text(json.dumps({'last_directory':p.name,'hashed_files':len(manifest),'elapsed_s':time.monotonic()-started}))
(O/'source_integrity.json').write_text(json.dumps({'files':manifest,'count':len(manifest),'bytes':sum(x['bytes'] for x in manifest),'scope':'Local Ubuntu snapshot hashes. No independent source-host transfer manifest was found; this is not a transfer SHA comparison.'},ensure_ascii=False,indent=2))
(O/'recording_inventory.json').write_text(json.dumps(inventory,ensure_ascii=False,indent=2))
results=[]
for name in C['batches']:
    b=O/name;b.mkdir(exist_ok=False)
    cmd=['/usr/bin/python3',str(O/'quality_main.py'),str(b)]
    with (b/'quality.log').open('w') as f:p=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
    results.append({'batch':name,'exit':p.returncode});(O/'quality_results.json').write_text(json.dumps(results,indent=2))
    if p.returncode:raise SystemExit(p.returncode)
(O/'audit_complete.json').write_text(json.dumps({'elapsed_s':time.monotonic()-started,'results':results},indent=2))
