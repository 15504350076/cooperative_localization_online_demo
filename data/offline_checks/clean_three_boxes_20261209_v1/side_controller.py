import json,pathlib,subprocess,time
O=pathlib.Path(__file__).parent
while not (O/'copy_complete.json').exists():time.sleep(5)
jobs=[]
for script in ['flag_candidates.py','verify_originals_and_copies.py']:
    f=(O/(script+'.log')).open('w');p=subprocess.Popen(['/usr/bin/python3',str(O/script)],stdout=f,stderr=subprocess.STDOUT);jobs.append((p,f,script))
results=[]
for p,f,script in jobs:
    rc=p.wait();f.close();results.append({'script':script,'exit':rc});(O/'side_results.json').write_text(json.dumps(results,indent=2))
    if rc:raise SystemExit(rc)
(O/'side_complete.json').write_text(json.dumps({'ok':True,'results':results},indent=2))
