#!/usr/bin/env python3
"""真实子进程和SQLite验证配置、空话题和Header顺序；不连接盒子。"""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def main():
    script = Path(__file__).with_name('preflight_box_sensors_20261130.py').resolve()
    with tempfile.TemporaryDirectory() as temporary:
        root = Path(temporary)
        for name, body in {
            'hostname': "print('192.168.1.'+__import__('os').environ.get('TEST_BOX','201'))",
            'pgrep': 'raise SystemExit(1)',
            'systemctl': "print('ActiveState=active')",
        }.items():
            p = root / name
            p.write_text(f'#!{sys.executable}\n'+body+'\n')
            p.chmod(0o755)
        fake = root / 'ros2'
        fake.write_text(f'#!{sys.executable}\n' + r'''
import json,os,signal,sqlite3,struct,sys,time
from pathlib import Path
a=sys.argv[1:]
if a[:2]==['topic','list']:
    b=os.environ.get('TEST_BOX','201')
    for n in [33,42,51]:print(f'/box{b}/camera_video{n}/image_nv12/compressed [sensor_msgs/msg/CompressedImage]')
    raise SystemExit(0)
i=a.index('-o');bag=Path(a[i+1]);bag.mkdir();topics=a[i+2:]
signal.signal(signal.SIGINT,lambda *_:sys.exit(0))
with sqlite3.connect(bag/'data_0.db3') as db:
    db.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT)')
    db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,data BLOB,timestamp INTEGER)')
    for k,topic in enumerate(topics,1):
        kind='sensor_msgs/msg/CompressedImage' if 'compressed' in topic else 'sensor_msgs/msg/Imu'
        db.execute('INSERT INTO topics VALUES(?,?,?)',(k,topic,kind))
        if topic==os.environ.get('EMPTY_TOPIC'):continue
        for n,stamp in enumerate([100,101,99,99]):
            raw=b'\x00\x01\x00\x00'+struct.pack('<iI',stamp,0)
            db.execute('INSERT INTO messages VALUES(?,?,?,?)',(k*10+n,k,raw,1000+n))
(bag/'environment.json').write_text(json.dumps({k:os.environ[k] for k in ['ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','RMW_IMPLEMENTATION']}))
try:
    while True:time.sleep(.01)
finally:
    (bag/'metadata.yaml').write_text('test metadata')
''')
        fake.chmod(0o755)
        for box, empty in [('201', ''), ('202', '/livox/imu'), ('203', '')]:
            output = root / ('case_'+box)
            env = dict(os.environ, PATH=str(root)+os.pathsep+os.environ['PATH'],
                       TEST_BOX=box, EMPTY_TOPIC=empty, ROS_DOMAIN_ID='99',
                       ROS_LOCALHOST_ONLY='9', RMW_IMPLEMENTATION='wrong_rmw')
            cmd = [sys.executable, str(script), '-b', box, '-s', 'imu,livox', '-d', '.7', '-o', str(output)]
            if box == '201':cmd.append('-c')
            p = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=20)
            assert p.returncode == bool(empty), p.stdout+p.stderr
            folder = next(output.glob('preflight_box*'))
            j = json.loads((folder/'检查结果.json').read_text())
            assert j['missing_topics'] == ([empty] if empty else []), j
            for v in j['streams'].values():
                assert v['count']==4 and v['backward_count']==1 and v['max_backward_ms']==2000
                assert v['repeat_count']==1 and v['zero_count']==0
            actual=json.loads((folder/'livox/environment.json').read_text())
            assert actual=={'ROS_DOMAIN_ID':'0','ROS_LOCALHOST_ONLY':'0' if box=='203' else '1',
                            'RMW_IMPLEMENTATION':'rmw_fastrtps_cpp' if box=='203' else 'rmw_cyclonedds_cpp'}
            if box=='201':
                assert len([v for v in j['streams'].values() if v['topic'].endswith('/compressed')])==3
            assert (folder/'检查结果.txt').exists() and (folder/'livox/data_0.db3').exists()
        for args in (['-b','202'], ['-b','201','-d','nan'], ['-b','201','-s','bad'], ['-b','203','-c']):
            p=subprocess.run([sys.executable,str(script),*args],env=env,capture_output=True,timeout=5)
            assert p.returncode==2
    print('PASS：三盒环境、子进程保存、JPEG选择、空话题和Header回退/重复原序统计；未连接实盒。')


if __name__ == '__main__':
    main()
