
import pathlib,subprocess,json,time,hashlib,sys
root=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
out=pathlib.Path(__file__).parent
commands=[
 ['cmake','-S',str(root),'-B',str(out/'native_build'),'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=OFF','-DCMAKE_INSTALL_LIBDIR=lib','-DCMAKE_INSTALL_PREFIX='+str(out/'sdk')],
 ['cmake','--build',str(out/'native_build'),'-j','4'],
 [str(out/'native_build/zju_coop_self_check')],
 ['cmake','--install',str(out/'native_build')],
 ['colcon','--log-base',str(out/'colcon_log'),'build','--base-paths',str(root/'ros2/zju_coop_ros2'),'--build-base',str(out/'ros_build'),'--install-base',str(out/'ros_install'),'--packages-select','zju_coop_ros2','--executor','sequential','--cmake-args','-DZJU_COOP_SDK_ROOT='+str(out/'sdk'),'-DBUILD_TESTING=OFF','-DCMAKE_BUILD_TYPE=Release']
]
result={'started_unix':time.time(),'commands':[],'source_hashes':{}}
for rel in ['CMakeLists.txt','include/zju_coop/c_api.h','ros2/zju_coop_ros2/src/cooperative_fusion_node.cpp','ros2/zju_coop_ros2/CMakeLists.txt','ros2/zju_coop_bringup/config/fusion.yaml']:
 result['source_hashes'][rel]=hashlib.sha256((root/rel).read_bytes()).hexdigest()
for i,cmd in enumerate(commands):
 print('RUN',cmd,flush=True)
 with (out/f'build_stage_{i}.log').open('w') as log:
  p=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,timeout=300)
 result['commands'].append({'command':cmd,'exit':p.returncode})
 (out/'build_progress.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
 if p.returncode:
  result['ok']=False;break
else:result['ok']=True
result['finished_unix']=time.time()
(out/'build_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
print(json.dumps({'ok':result['ok'],'elapsed_s':result['finished_unix']-result['started_unix']}),flush=True)
