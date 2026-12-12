import json,pathlib,subprocess,time
O=pathlib.Path(__file__).parent;results=[]
while not (O/'rte_extended_complete.json').exists():time.sleep(5)
assert json.loads((O/'rte_extended_complete.json').read_text())['ok']
for script in ['summarize_variants.py','rte_diagnosis.py','plot_rte.py']:
    with (O/(script+'_final.log')).open('w') as f:p=subprocess.run(['/usr/bin/python3',str(O/script)],stdout=f,stderr=subprocess.STDOUT)
    results.append({'script':script,'exit':p.returncode});(O/'finish_results.json').write_text(json.dumps(results,indent=2))
    if p.returncode:raise SystemExit(p.returncode)
files=[str(p) for p in (O/'figures').iterdir() if p.suffix in ['.png','.pdf','.svg']]
with (O/'figure_file_checks.log').open('w') as f:p=subprocess.run(['/usr/bin/python3',str(O/'check_figure.py'),'--strict']+files,stdout=f,stderr=subprocess.STDOUT)
results.append({'script':'figure_file_checks','exit':p.returncode});(O/'finish_results.json').write_text(json.dumps(results,indent=2));assert p.returncode==0
fonts={}
for pdf in (O/'figures').glob('*.pdf'):
    p=subprocess.run(['pdffonts',str(pdf)],capture_output=True,text=True);assert p.returncode==0
    lines=p.stdout.splitlines()[2:];assert lines and all('yes yes yes' in line for line in lines),(pdf,p.stdout)
    fonts[pdf.name]=p.stdout
(O/'figure_font_checks.json').write_text(json.dumps(fonts,indent=2))
with (O/'report_build.log').open('w') as f:p=subprocess.run(['/usr/bin/python3',str(O/'build_report.py')],stdout=f,stderr=subprocess.STDOUT)
results.append({'script':'build_report.py','exit':p.returncode});(O/'finish_results.json').write_text(json.dumps(results,indent=2));assert p.returncode==0
(O/'finish_complete.json').write_text(json.dumps({'ok':True,'results':results},indent=2))
