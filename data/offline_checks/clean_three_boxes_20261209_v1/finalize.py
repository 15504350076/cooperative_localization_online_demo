import json,pathlib,subprocess,time
O=pathlib.Path(__file__).parent
while not (O/'analysis_complete.json').exists() or not (O/'side_complete.json').exists():time.sleep(5)
results=[]
for script in ['verify_replay_inputs.py','compare_results.py','audit_ready_quality.py','plot_confirmed_event.py']:
    with (O/(script+'.log')).open('w') as f:p=subprocess.run(['/usr/bin/python3',str(O/script)],stdout=f,stderr=subprocess.STDOUT)
    results.append({'script':script,'exit':p.returncode});(O/'finalize_progress.json').write_text(json.dumps(results,indent=2));assert p.returncode==0
cmd='source /opt/ros/humble/setup.bash; exec /usr/bin/python3 '+str(O/'check_rosbag_info.py')
with (O/'rosbag_info.log').open('w') as f:p=subprocess.run(['/bin/bash','-c',cmd],stdout=f,stderr=subprocess.STDOUT)
assert p.returncode==0
root=pathlib.Path(json.loads((O/'config.json').read_text())['root']);checker=root/'data/offline_checks/new_three_boxes_20261209_review/check_figure.py';files=[str(p) for p in (O/'figures').iterdir() if p.suffix in ['.png','.pdf','.svg']]
with (O/'figure_check.log').open('w') as f:p=subprocess.run(['/usr/bin/python3',str(checker),'--strict']+files,stdout=f,stderr=subprocess.STDOUT)
assert p.returncode==0
p=subprocess.run(['pdffonts',str(O/'figures/confirmed_event.pdf')],capture_output=True,text=True);assert p.returncode==0 and 'yes yes yes' in p.stdout
(O/'figure_checks.json').write_text(json.dumps({'strict_exit':0,'font_check':p.stdout,'layout':json.loads((O/'figures/layout_audit.json').read_text())},ensure_ascii=False,indent=2))
with (O/'report_build.log').open('w') as f:p=subprocess.run(['/usr/bin/python3',str(O/'build_clean_report.py')],stdout=f,stderr=subprocess.STDOUT)
assert p.returncode==0
(O/'finalize_complete.json').write_text(json.dumps({'ok':True,'steps':results},indent=2))
