import json,pathlib,re,subprocess
O=pathlib.Path(__file__).parent;M=json.loads((O/'copy_manifest.json').read_text());results=[]
for x in M['databases']:
    uri=str(pathlib.Path(x['copy_db']).parent);p=subprocess.run(['ros2','bag','info',uri],capture_output=True,text=True);assert p.returncode==0,(uri,p.stderr)
    match=re.search(r'Messages:\s+(\d+)',p.stdout);expected=sum(x['after_counts'].values());assert match and int(match.group(1))==expected,(uri,p.stdout)
    results.append({'bag_uri':uri,'exit':p.returncode,'messages':expected,'stdout':p.stdout})
(O/'rosbag_info_verification.json').write_text(json.dumps({'ok':True,'bags':results},ensure_ascii=False,indent=2))
