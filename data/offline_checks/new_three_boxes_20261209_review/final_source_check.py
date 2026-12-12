import hashlib,json,pathlib,time
O=pathlib.Path(__file__).parent;R=pathlib.Path(json.loads((O/'config.json').read_text())['root']);before=json.loads((O/'source_integrity.json').read_text());start=time.monotonic();files=[]
for x in before['files']:
    p=pathlib.Path(x['path']);h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(4*1024*1024),b''):h.update(block)
    stat=p.stat();match=h.hexdigest()==x['sha256'] and stat.st_size==x['bytes'] and stat.st_mtime_ns==x['mtime_ns'];assert match,p
    files.append({'path':str(p),'sha256':h.hexdigest(),'match':True})
source=json.loads((O/'algorithm_source_snapshot.json').read_text());source.update(json.loads((O/'source_before.json').read_text()))
for p,digest in source.items():assert hashlib.sha256((R/p).read_bytes()).hexdigest()==digest,p
build=json.loads((O/'build_complete.json').read_text())
for p,digest in build['binary_hashes'].items():assert hashlib.sha256((O/p).read_bytes()).hexdigest()==digest,p
(O/'final_source_verification.json').write_text(json.dumps({'ok':True,'raw_files_rehashed':len(files),'raw_bytes':before['bytes'],'algorithm_sources_unchanged':len(source),'binaries_unchanged':len(build['binary_hashes']),'wall_s':time.monotonic()-start,'files':files},indent=2,ensure_ascii=False))
