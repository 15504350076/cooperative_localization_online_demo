import pathlib,subprocess,json,time
o=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo/data/offline_checks/rte_latest_static_20261203_220728')
jobs=[{'name': 'recorded_raw', 'input': 'recorded_raw_imu_ranges.csv', 'output': 'rte_recorded_raw_output.csv'}, {'name': 'ideal_stationary', 'input': 'ideal_stationary_odometry_ranges.csv', 'output': 'rte_ideal_stationary_output.csv'}]
running=[]
for job in jobs:
 f=(o/(job['name']+'.log')).open('w')
 cmd=[str(o/'evaluate_rte'),str(o/job['input']),str(o/job['output'])]
 p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT)
 running.append((p,f,job,time.monotonic()))
(o/'run_pids.json').write_text(json.dumps([{'name':j['name'],'pid':p.pid} for p,f,j,t in running]))
results=[]
for p,f,j,t in running:
 rc=p.wait();f.close()
 results.append({'name':j['name'],'exit':rc,'wall_since_launch_s':time.monotonic()-t})
 (o/'run_results.json').write_text(json.dumps(results,indent=2))
