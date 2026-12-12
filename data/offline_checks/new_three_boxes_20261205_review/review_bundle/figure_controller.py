import pathlib,json,subprocess
o=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo/data/offline_checks/new_three_boxes_20261205_review')

with (o/'figures_final.log').open('w') as f:p=subprocess.run(['/usr/bin/python3',str(o/'plot_latest.py'),str(o),'--final'],stdout=f,stderr=subprocess.STDOUT)
results={'plot_exit':p.returncode}
if p.returncode==0:
 files=[str(p) for p in (o/'figures').iterdir() if p.suffix in ['.png','.pdf','.svg']]
 with (o/'figure_file_checks.log').open('w') as f:x=subprocess.run(['/usr/bin/python3',str(o/'check_figure.py'),'--strict']+files,stdout=f,stderr=subprocess.STDOUT)
 results['file_check_exit']=x.returncode
 fonts={}
 for p in (o/'figures').glob('*.pdf'):
  x=subprocess.run(['pdffonts',str(p)],capture_output=True,text=True);fonts[p.name]={'exit':x.returncode,'stdout':x.stdout}
 results['pdf_fonts']=fonts
(o/'figure_export_result.json').write_text(json.dumps(results,indent=2))
