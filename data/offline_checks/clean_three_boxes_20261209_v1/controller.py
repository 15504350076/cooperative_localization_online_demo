import json,pathlib,subprocess,time
O=pathlib.Path(__file__).parent
while not (O/'copy_complete.json').exists():
    time.sleep(5)
assert json.loads((O/'copy_complete.json').read_text())['ok'];C=json.loads((O/'config.json').read_text());results=[]
for b in C['batches']:
    for script in ['evaluate_main.py','geometry_and_phases.py']:
        with (O/(b+'_'+script+'.log')).open('w') as f:p=subprocess.run(['/usr/bin/python3',str(O/script),str(O/b)],stdout=f,stderr=subprocess.STDOUT)
        results.append({'batch':b,'script':script,'exit':p.returncode});(O/'evaluation_results.json').write_text(json.dumps(results,indent=2))
        if p.returncode:raise SystemExit(p.returncode)
(O/'evaluation_complete.json').write_text(json.dumps({'ok':True,'results':results},indent=2))
with (O/'replay_controller.log').open('w') as f:p=subprocess.run(['/usr/bin/python3',str(O/'replay_cleaned.py')],stdout=f,stderr=subprocess.STDOUT)
assert p.returncode==0
with (O/'summarize_clean_rte.log').open('w') as f:p=subprocess.run(['/usr/bin/python3',str(O/'summarize_clean_rte.py')],stdout=f,stderr=subprocess.STDOUT)
assert p.returncode==0
(O/'analysis_complete.json').write_text(json.dumps({'ok':True},indent=2))
