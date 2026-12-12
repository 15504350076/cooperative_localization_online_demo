import pathlib,json,subprocess,time
o=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo/data/offline_checks/new_three_boxes_20261205_review')
r=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
old=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo/data/offline_checks/rte_latest_static_20261203_220728')

steps=[]
commands=[['/usr/bin/python3',str(o/'prepare_rte_latest.py'),str(o)],
 ['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',str(r/'tools/evaluate_rte.cpp'),'-I'+str(r/'include'),'-L'+str(old/'build'),'-lzju_coop_rte','-lzju_coop','-Wl,-rpath,'+str(old/'build'),'-o',str(o/'evaluate_rte')],
 [str(old/'build/zju_coop_three_rte_self_check')],[str(old/'build/zju_coop_rte_self_check')]]
for i,cmd in enumerate(commands):
 with (o/('rte_setup_'+str(i)+'.log')).open('w') as f:p=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
 steps.append({'command':cmd,'exit':p.returncode});(o/'rte_setup_results.json').write_text(json.dumps(steps,indent=2))
 if p.returncode:raise SystemExit(p.returncode)
cases=json.loads((o/'rte_cases_protocol.json').read_text())['cases'];jobs=[]
for c in cases:
 f=(o/(c['name']+'_rte.log')).open('w');cmd=[str(o/'evaluate_rte'),str(o/c['input_file']),str(o/c['output_file'])]
 p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT);jobs.append((p,f,c))
(o/'rte_pids.json').write_text(json.dumps([{'case':c['name'],'pid':p.pid} for p,f,c in jobs]))
results=[]
for p,f,c in jobs:
 rc=p.wait();f.close();results.append({'case':c['name'],'exit':rc});(o/'rte_run_results.json').write_text(json.dumps(results,indent=2))
