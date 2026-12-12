import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
import uwb_transport_20261130 as t

with TemporaryDirectory() as d:
    root = Path(d)
    with patch.object(t, 'CONFIG', root/'config.json'), patch.object(t, 'PROC', root), \
         patch.dict(os.environ, {'CYCLONEDDS_URI': 'stale camera setting'}):
        env = t.uwb_env()
        assert env['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp' and 'CYCLONEDDS_URI' not in env
        t.CONFIG.write_text(json.dumps({'FASTRTPS_DEFAULT_PROFILES_FILE': '/mesh.xml'}))
        assert t.uwb_env()['FASTRTPS_DEFAULT_PROFILES_FILE'] == '/mesh.xml'
        process = root/'123';process.mkdir()
        (process/'environ').write_text('RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\0CYCLONEDDS_URI=driver\0')
        with patch.object(t.subprocess, 'run', return_value=SimpleNamespace(stdout='123')):
            active = t.uwb_env(running=True)
            assert active['RMW_IMPLEMENTATION'] == 'rmw_cyclonedds_cpp'
            assert active['CYCLONEDDS_URI'] == 'driver' and 'FASTRTPS_DEFAULT_PROFILES_FILE' not in active
        with patch.object(t.subprocess, 'run', return_value=SimpleNamespace(stdout='')):
            assert t.uwb_env(running=True)['FASTRTPS_DEFAULT_PROFILES_FILE'] == '/mesh.xml'
        t.CONFIG.write_text('{"unknown":"bad"}')
        try:t.uwb_env()
        except ValueError:pass
        else:raise AssertionError('bad public config accepted')
print('PASS：默认兼容、隔离其他传感器环境、本盒启动配置、跟随实际驱动、无驱动回退和配置入口校验')
