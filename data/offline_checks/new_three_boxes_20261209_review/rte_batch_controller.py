import csv,heapq,json,pathlib,subprocess,time
from concurrent.futures import ThreadPoolExecutor,as_completed
import numpy as np

O=pathlib.Path(__file__).parent;C=json.loads((O/'config.json').read_text());cases=[]
DT=np.dtype([('t','<u8'),('received','<u8'),('gyro','<f8',3),('accel','<f8',3)])
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def prepare(batch):
    b=O/batch;S=json.loads((b/'evaluation_summary.json').read_text());P=json.loads((b/'phase_summary.json').read_text());Q=json.loads((b/'quality_summary.json').read_text())
    assert all(x['streams']['imu']['backwards']==0 and x['streams']['imu']['duplicates']==0 for x in Q['boxes'].values())
    start,end=S['common_start_ns'],S['common_end_ns']
    selected=[{'name':batch+'_startup_60s','start_ns':start,'end_ns':min(end,start+60_000_000_000),'criterion':'First60s of common packet interval; fresh independent10s IMU static initialization.'}]
    motion=next((p for p in P['phases'] if p['name']=='motion_envelope'),None)
    if motion and motion['start_ns']-start>=30_000_000_000:
        selected.append({'name':batch+'_transition_150s','start_ns':motion['start_ns']-30_000_000_000,'end_ns':min(end,motion['start_ns']+120_000_000_000),'criterion':'Fresh restart30s before first data-defined GNSS motion, through120s after; GNSS selects the slice only. Zero initial speed, heights and lever arms are unmeasured assumptions.'})
    raw=[np.memmap(b/f'inputs/imu_{box}_raw_flu.bin',dtype=DT,mode='r') for box in [201,202,203]]
    shared=read(b/'uwb_shared_201.csv')
    gt={}
    for box in [201,202,203]:
        rows=read(b/f'gnss_{box}_enu.csv');gt[box]=(np.array([int(x['header_ns']) for x in rows],np.int64),np.array([[float(x[k]) for k in ['east_m','north_m']] for x in rows]))
    for case in selected:
        a,z=case['start_ns'],case['end_ns'];imus=[]
        for ar in raw:
            lo,hi=np.searchsorted(ar['t'],[a,z],side='left');imus.append(ar[lo:hi])
        rr0=[x for x in shared if a<=int(x['header_ns'])<=z];rr=sorted([x for x in rr0 if np.isfinite(float(x['distance_m']))],key=lambda x:int(x['header_ns']))
        def imugen(n):
            for i,x in enumerate(imus[n]):yield int(x['t']),0,n,i
        def rgen():
            for i,x in enumerate(rr):yield int(x['header_ns']),1,0,i
        path=O/(case['name']+'_input.csv')
        with path.open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['kind','timestamp_ns','node_id','target_id']+[f'v{k}' for k in range(10)])
            for t,kind,n,i in heapq.merge(*(imugen(n) for n in range(3)),rgen()):
                if kind==0:
                    x=imus[n][i];w.writerow(['I',t,n+1,0]+[format(float(v),'.17g') for v in [*x['gyro'],*x['accel'],0,0,0,0]])
                else:
                    x=rr[i];w.writerow(['R',t,int(x['src']),int(x['dst']),format(float(x['distance_m']),'.17g'),.1,0,0,0,0,0,0,0,0])
        movement={}
        for box,(tt,xy) in gt.items():
            mask=(tt>=a)&(tt<a+10_000_000_000);p=xy[mask]
            movement[str(box)]={'n':len(p),'first10s_xy_extent_m':float(np.linalg.norm(np.ptp(p,axis=0))) if len(p)>1 else None,'first10s_displacement_m':float(np.linalg.norm(p[-1]-p[0])) if len(p)>1 else None}
        case.update(batch=batch,duration_s=(z-a)/1e9,input_file=path.name,output_file=case['name']+'_output.csv',raw_imu_count=[len(ar) for ar in imus],range_count=len(rr),nonfinite_ranges_excluded=len(rr0)-len(rr),gnss_initialization_window=movement)
    return selected

def run(case):
    t=time.monotonic();cmd=[str(O/'evaluate_rte'),str(O/case['input_file']),str(O/case['output_file'])]
    with (O/(case['name']+'.log')).open('w') as f:
        p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT)
        (O/(case['name']+'_pid.json')).write_text(json.dumps({'pid':p.pid,'case':case['name']}));rc=p.wait()
    return {'case':case['name'],'exit':rc,'wall_s':time.monotonic()-t}

with ThreadPoolExecutor(max_workers=2) as pool:
    futures=[]
    for batch in C['batches']:
        b=O/batch
        while not (b/'phase_summary.json').exists() or not (O/'build_complete.json').exists():time.sleep(5)
        for case in prepare(batch):
            cases.append(case)
            protocol={'scope':'Six bounded diagnostics (startup60s and static-to-motion150s for each batch); not a full-record RTE run.','cases':cases,'conditions':'Unchanged official tools/evaluate_rte.cpp; raw1kHz FRD->FLU gyro/force, no AHRS/GNSS input; independent10s static initialization with zero local position/yaw/velocity; default noise,5s RTE window,128samples/edge,10m motion gate,200ms solve interval,zero heights/lever arms; Header-sorted zero-delay offline model. Range0.1m standard deviation is assumed.','selection_note':'GNSS>=3m/5s envelope is descriptive; check initial10s GNSS extent. Static-IMU low variance does not prove zero velocity.'}
            (O/'rte_protocol.json').write_text(json.dumps(protocol,ensure_ascii=False,indent=2))
            futures.append(pool.submit(run,case))
    results=[]
    for future in as_completed(futures):
        results.append(future.result());(O/'rte_run_results.json').write_text(json.dumps(results,indent=2))
(O/'rte_complete.json').write_text(json.dumps({'ok':all(x['exit']==0 for x in results),'results':results},indent=2))
