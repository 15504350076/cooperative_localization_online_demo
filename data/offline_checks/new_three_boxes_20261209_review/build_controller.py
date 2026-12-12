import hashlib,json,pathlib,subprocess,time
O=pathlib.Path(__file__).parent;R=pathlib.Path(json.loads((O/'config.json').read_text())['root'])
files=[R/'CMakeLists.txt']+[p for folder in ['src','include','cmake'] for p in (R/folder).rglob('*') if p.is_file() and p.suffix in ['.cpp','.h','.hpp','.cmake','.txt']]
(O/'algorithm_source_snapshot.json').write_text(json.dumps({str(p.relative_to(R)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},indent=2))
commands=[['cmake','-S',str(R),'-B',str(O/'build'),'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=ON','-DZJU_COOP_BUILD_RTE=ON'],['cmake','--build',str(O/'build'),'--target','zju_coop_self_check','zju_coop_three_rte_self_check','zju_coop_rte_self_check','-j2'],[str(O/'build/zju_coop_self_check')],[str(O/'build/zju_coop_three_rte_self_check')],[str(O/'build/zju_coop_rte_self_check')],['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',str(R/'tools/evaluate_rte.cpp'),'-I'+str(R/'include'),'-L'+str(O/'build'),'-lzju_coop_rte','-lzju_coop','-Wl,-rpath,'+str(O/'build'),'-o',str(O/'evaluate_rte')]]
results=[]
for i,cmd in enumerate(commands):
    start=time.monotonic()
    with (O/f'build_{i}.log').open('w') as f:p=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
    results.append({'command':cmd,'exit':p.returncode,'wall_s':time.monotonic()-start});(O/'build_results.json').write_text(json.dumps(results,indent=2))
    if p.returncode:raise SystemExit(p.returncode)
(O/'build_complete.json').write_text(json.dumps({'results':results,'binary_hashes':{str(p.relative_to(O)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [O/'build/libzju_coop.so',O/'build/libzju_coop_rte.so',O/'evaluate_rte']}} ,indent=2))
