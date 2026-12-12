import json,pathlib,subprocess,time
O=pathlib.Path(__file__).parent;C=json.loads((O/'config.json').read_text());results=[]
for batch in C['batches']:
    b=O/batch
    while not (b/'quality_summary.json').exists() or 'wall_s' not in json.loads((b/'quality_summary.json').read_text()) or not (O/'build_complete.json').exists():time.sleep(5)
    for script in ['evaluate_main.py','geometry_and_phases.py']:
        start=time.monotonic()
        with (b/(script+'.log')).open('w') as f:p=subprocess.run(['/usr/bin/python3',str(O/script),str(b)],stdout=f,stderr=subprocess.STDOUT)
        results.append({'batch':batch,'script':script,'exit':p.returncode,'wall_s':time.monotonic()-start});(O/'evaluation_results.json').write_text(json.dumps(results,indent=2))
        if p.returncode:raise SystemExit(p.returncode)
(O/'evaluation_complete.json').write_text(json.dumps(results,indent=2))
