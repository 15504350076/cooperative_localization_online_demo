import csv,hashlib,json,pathlib,subprocess,time
from concurrent.futures import ThreadPoolExecutor,as_completed
O=pathlib.Path(__file__).parent;R=pathlib.Path(json.loads((O/'config.json').read_text())['root']);B=R/'data/offline_checks/new_three_boxes_20261209_review';P=json.loads((B/'rte_extended_protocol.json').read_text());cases=[]
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()
def run(c):
    t=time.monotonic()
    with (O/(c['name']+'.log')).open('w') as f:p=subprocess.run([str(B/'evaluate_rte_gate1'),str(O/c['input_file']),str(O/c['output_file'])],stdout=f,stderr=subprocess.STDOUT)
    return {'case':c['name'],'exit':p.returncode,'wall_s':time.monotonic()-t}
with ThreadPoolExecutor(max_workers=2) as pool:
    futures=[]
    for base in P['cases']:
        c=dict(base);batch=c['batch'];a,z=c['start_ns'],c['end_ns'];source=B/c['input_file'];assert sha(source)==c['input_sha256']
        with (O/batch/'uwb_shared_201.csv').open(encoding='utf-8-sig') as f:allowed={(int(x['header_ns']),int(x['src']),int(x['dst']),float(x['distance_m'])) for x in csv.DictReader(f) if a<=int(x['header_ns'])<=z}
        name=c['name']+'_clean';target=O/(name+'_input.csv');before_i=hashlib.sha256();after_i=hashlib.sha256();removed=[];count_i=0;count_r=0
        with source.open(newline='') as source_csv,target.open('w',newline='') as out:
            out.write(source_csv.readline())
            for line in source_csv:
                fields=line.rstrip('\r\n').split(',')
                if fields[0]=='I':before_i.update(line.encode());out.write(line);after_i.update(line.encode());count_i+=1
                else:
                    assert fields[0]=='R';key=(int(fields[1]),int(fields[2]),int(fields[3]),float(fields[4]))
                    if key in allowed:out.write(line);count_r+=1
                    else:removed.append({'timestamp_ns':key[0],'src':key[1],'dst':key[2],'distance_m':key[3]})
        assert before_i.digest()==after_i.digest() and count_i==sum(c['raw_imu_count'])
        c.update(name=name,baseline_name=base['name'],input_file=target.name,output_file=name+'_output.csv',input_sha256=sha(target),range_count=count_r,removed_ranges=removed,imu_rows_unchanged=count_i,imu_row_stream_sha256=after_i.hexdigest())
        cases.append(c);(O/'clean_replay_protocol.json').write_text(json.dumps({'cases':cases,'scope':'Same600s intervals, executable,1m motion gate and all noise/initialization parameters as baseline; only data filtering differs. Header/record times and all IMU rows unchanged.','executable':str(B/'evaluate_rte_gate1'),'executable_sha256':sha(B/'evaluate_rte_gate1')},ensure_ascii=False,indent=2));futures.append(pool.submit(run,c))
    results=[]
    for future in as_completed(futures):
        results.append(future.result());(O/'clean_replay_results.json').write_text(json.dumps(results,indent=2))
(O/'clean_replay_complete.json').write_text(json.dumps({'ok':all(x['exit']==0 for x in results),'results':results},indent=2))
