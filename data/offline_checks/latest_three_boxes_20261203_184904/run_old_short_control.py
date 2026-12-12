
import subprocess,pathlib,os,signal,time,json,hashlib
out=pathlib.Path(__file__).parent
root=pathlib.Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
bag=out/'reference201_first30s'
config=root/'ros2/zju_coop_bringup/config/fusion.yaml'
cmds={
 'fusion':['ros2','launch','zju_coop_bringup','uwb_only.launch.py','domain_id:=89','fusion_config:='+str(config)],
 'recorder':['ros2','bag','record','--output',str(out/'replay_old_short_raw'),'/uwb/range','/cooperative_localization/poses_2d'],
 'player':['ros2','bag','play',str(bag),'--topics','/uwb/range','--delay','3']
}
meta={'started_unix':time.time(),'mode':'old_installation_first30s_control','ros_domain_id':89,'localhost_only':1,'commands':cmds,'playback_rate':1.0,'source_bag':str(bag),'hashes':{}}
for p in [root/'install/ros2-uwb-online/zju_coop_ros2/lib/zju_coop_ros2/zju_cooperative_fusion_node',root/'install/ros2-uwb-online/zju_coop_ros2/lib/libzju_coop.so',config]:
 meta['hashes'][str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
(out/'old_short_replay_protocol.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2))
procs={};logs={}
def launch(name):
 logs[name]=(out/(name+'_old_short.log')).open('w')
 p=subprocess.Popen(cmds[name],stdout=logs[name],stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
 procs[name]=p
 return p
def stop(name):
 p=procs.get(name)
 if p and p.poll() is None:
  os.killpg(p.pid,signal.SIGINT)
  try:p.wait(timeout=25)
  except subprocess.TimeoutExpired:
   os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=10)
 return p.returncode if p else None
try:
 launch('fusion');time.sleep(3)
 if procs['fusion'].poll() is not None:raise RuntimeError('fusion exited before recording')
 launch('recorder');time.sleep(3)
 if procs['recorder'].poll() is not None:raise RuntimeError('recorder exited before playback')
 launch('player')
 while procs['player'].poll() is None:
  status={'elapsed_wall_s':time.time()-meta['started_unix'],'pids':{n:p.pid for n,p in procs.items()},'codes':{n:p.poll() for n,p in procs.items()}}
  (out/'old_short_replay_progress.json').write_text(json.dumps(status))
  if procs['fusion'].poll() is not None or procs['recorder'].poll() is not None:raise RuntimeError('fusion or recorder stopped during playback')
  if status['elapsed_wall_s']>720:raise TimeoutError('playback exceeded 720 seconds')
  time.sleep(2)
 meta['player_exit']=procs['player'].returncode
 time.sleep(2)
 meta['recorder_exit']=stop('recorder')
 meta['fusion_exit']=stop('fusion')
 meta['ok']=meta['player_exit']==0 and (out/'replay_old_short_raw/metadata.yaml').is_file()
except Exception as exc:
 meta['ok']=False;meta['error']=type(exc).__name__+': '+str(exc)
finally:
 for name in ['player','recorder','fusion']:stop(name)
 meta['finished_unix']=time.time();meta['wall_duration_s']=meta['finished_unix']-meta['started_unix']
 (out/'old_short_replay_result.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2))
 print(json.dumps({'ok':meta['ok'],'wall_duration_s':meta['wall_duration_s'],'error':meta.get('error')}),flush=True)
