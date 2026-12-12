
import pathlib,json,hashlib,time
root=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
group=root/'data/field_support_20261202/static_10min_three_groups/第1组'
out=pathlib.Path(__file__).parent
result={'started_unix':time.time(),'files':[]}
for box in [201,202,203]:
 manifest=json.loads((group/f'盒{box}/下载校验.json').read_text())
 for entry in manifest['files']:
  p=pathlib.Path(entry['local'])
  h=hashlib.sha256()
  with p.open('rb') as f:
   for chunk in iter(lambda:f.read(8*1024*1024),b''):h.update(chunk)
  actual=h.hexdigest()
  row={'box':box,'path':str(p),'bytes':p.stat().st_size,'expected_bytes':entry['bytes'],'sha256':actual,'expected_sha256':entry['sha256']}
  row['ok']=row['bytes']==row['expected_bytes'] and actual==row['expected_sha256']
  result['files'].append(row)
  (out/'integrity_progress.json').write_text(json.dumps({'checked':len(result['files']),'last_box':box,'last_file':p.name,'ok':row['ok']}))
result['finished_unix']=time.time()
result['ok']=all(e['ok'] for e in result['files'])
result['total_bytes']=sum(e['bytes'] for e in result['files'])
(out/'integrity_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
print(json.dumps({'files':len(result['files']),'bytes':result['total_bytes'],'ok':result['ok'],'elapsed_s':result['finished_unix']-result['started_unix']}),flush=True)
