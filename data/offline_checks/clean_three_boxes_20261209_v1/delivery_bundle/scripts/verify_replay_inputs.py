import csv,hashlib,json,pathlib
O=pathlib.Path(__file__).parent;R=pathlib.Path(json.loads((O/'config.json').read_text())['root']);B=R/'data/offline_checks/new_three_boxes_20261209_review';P=json.loads((O/'clean_replay_protocol.json').read_text());results=[]
for c in P['cases']:
    source=B/(c['baseline_name']+'_input.csv');target=O/c['input_file'];hash_original=hashlib.sha256();hash_copy=hashlib.sha256();count=0
    with source.open(newline='') as a,target.open(newline='') as b:
        a_i=(x for x in a if x.startswith('I,'));b_i=(x for x in b if x.startswith('I,'))
        for x in a_i:
            y=next(b_i,None);assert x==y
            hash_original.update(x.encode());hash_copy.update(y.encode());count+=1
        assert next(b_i,None) is None
    assert count==c['imu_rows_unchanged'] and hash_original.hexdigest()==hash_copy.hexdigest()==c['imu_row_stream_sha256']
    n=0
    with target.open() as f:
        for row in csv.DictReader(f):
            if row['kind']=='R':assert float(row['v0'])>0;n+=1
    assert n==c['range_count'];h=hashlib.sha256()
    with target.open('rb') as f:
        for block in iter(lambda:f.read(4*1024*1024),b''):h.update(block)
    assert h.hexdigest()==c['input_sha256'];results.append({'case':c['name'],'actual_imu_rows_read_back_and_equal':count,'actual_range_rows':n,'actual_input_sha256_matches':True})
assert hashlib.sha256(pathlib.Path(P['executable']).read_bytes()).hexdigest()==P['executable_sha256']
(O/'replay_input_verification.json').write_text(json.dumps({'ok':True,'cases':results},indent=2))
