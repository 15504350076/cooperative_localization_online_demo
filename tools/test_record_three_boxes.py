#!/usr/bin/env python3
"""离线验证三盒录包放行协议和总目录压缩：不需要盒子或ROS。"""

from pathlib import Path
from contextlib import redirect_stdout
import io
import os
import subprocess
import sys
import tarfile
import tempfile
import time
from types import SimpleNamespace
from unittest.mock import patch

from record_three_boxes import READY, command_for, pack_results
import record_box_uwb_imu_livox as recorder


def main():
    # 驱动未显式设置RMW是合法的；不能与没找到驱动混为一谈。
    for environment, expected in ((b'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\0', 'rmw_cyclonedds_cpp'),
                                  (b'PATH=/usr/bin\0', ''),
                                  (b'RMW_IMPLEMENTATION=\0', '')):
        with patch.object(recorder.subprocess, 'run', return_value=SimpleNamespace(stdout='1048\n')), \
                patch.object(Path, 'read_bytes', return_value=environment):
            assert recorder.livox_rmw() == expected
    with patch.object(recorder.subprocess, 'run', return_value=SimpleNamespace(stdout='')), \
            redirect_stdout(io.StringIO()) as output:
        assert recorder.livox_rmw() is None
        assert '未找到正在运行的 Livox 驱动' in output.getvalue()
    with patch.object(recorder.subprocess, 'run', return_value=SimpleNamespace(stdout='1048\n')), \
            patch.object(Path, 'read_bytes', side_effect=PermissionError('permission denied')), \
            redirect_stdout(io.StringIO()) as output:
        assert recorder.livox_rmw() is None
        assert '无法读取 Livox 驱动（PID 1048）的环境' in output.getvalue()

    with tempfile.TemporaryDirectory() as directory:
        worker = Path(directory) / "fake_recorder.py"
        worker.write_text("import sys\nprint('STARTED', *sys.argv[1:], flush=True)\n")
        processes = []
        try:
            for box, include_poses in ((box, enabled and box == "201")
                                       for enabled in (False, True)
                                       for box in ("201", "202", "203")):
                command = command_for(box, worker, "common_run", 180, include_poses)
                assert ('source /home/firefly/zju_coop_ws/install/ros2-box/setup.bash' in command) == include_poses
                # 本测试只替换ROS环境加载，不替换真实bash等待/exec协议。
                command = "\n".join(line for line in command.splitlines()
                                    if not line.startswith("source "))
                process = subprocess.Popen(["bash", "-c", command], stdin=subprocess.PIPE,
                                           stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                           text=True)
                processes.append((box, include_poses, process))
            for _, _, process in processes:
                assert process.stdout.readline().strip() == READY
            time.sleep(0.1)
            assert all(process.poll() is None for _, _, process in processes)
            for _, _, process in processes:
                process.stdin.write("GO\n")
                process.stdin.flush()
            for box, include_poses, process in processes:
                output, errors = process.communicate(timeout=5)
                assert process.returncode == 0, errors
                assert f"--box-id {box} --run-id common_run --duration 180" in output, output
                assert ('--include-poses' in output) == include_poses, output
        finally:
            for _, _, process in processes:
                if process.poll() is None:
                    process.kill()
                process.wait()
        root = Path(directory) / "three_boxes_test"
        root.mkdir()
        for box in ("201", "202", "203"):
            (root / f"uwb_imu_livox_v{box}_test.tar.gz").write_bytes(b"sample bag")
            (root / f"box{box}.log").write_text(f"box{box} finished\n")
        archive = pack_results(root)
        assert archive == root.with_suffix(".tar.gz")
        assert len(list(root.iterdir())) == 6, "打包不应删除原文件"
        with tarfile.open(archive, "r:gz") as tar:
            names = set(tar.getnames())
            assert names == {root.name} | {f"{root.name}/{p.name}" for p in root.iterdir()}
            for path in root.iterdir():
                assert tar.extractfile(f"{root.name}/{path.name}").read() == path.read_bytes()

        # 运行真实单盒入口和打包，只替换ROS录包子进程，检查新增位置不会挤掉IMU或雷达。
        for case, (box, include_poses, radar_rmw) in enumerate((('201', False, 'rmw_fastrtps_cpp'),
                                                              ('201', True, 'rmw_fastrtps_cpp'),
                                                              ('202', False, 'rmw_cyclonedds_cpp'),
                                                              ('203', False, ''))):
            calls = []

            def fake_popen(command, **kwargs):
                bag = Path(command[4])
                bag.mkdir()
                (bag / 'metadata.yaml').write_text('rosbag2_bagfile_information: {}\n')
                calls.append((bag.name, command[5:], kwargs['env']))
                return SimpleNamespace(poll=lambda: 0)

            arguments = ['recorder', '--box-id', box, '--run-id', f'case{case}',
                         '--duration', '0.001', '--output-dir', directory]
            if include_poses:
                arguments.append('--include-poses')
            with patch.object(sys, 'argv', arguments), \
                    patch.dict(os.environ, {'RMW_IMPLEMENTATION': 'inherited_wrong_rmw'}), \
                    patch.object(recorder, 'livox_rmw', return_value=radar_rmw), \
                    patch.object(recorder.subprocess, 'Popen', side_effect=fake_popen), \
                    patch.object(recorder.subprocess, 'run'), redirect_stdout(io.StringIO()):
                assert recorder.main() == 0
            topics = {name: (values, env) for name, values, env in calls}
            assert set(topics) == {'uwb', 'imu', 'livox'}
            assert topics['imu'][0] == ['/imu/raw']
            assert topics['livox'][0] == ['/livox/lidar', '/livox/imu']
            assert topics['uwb'][0] == ['/uwb/range'] + (
                ['/node/id', '/cooperative_localization/poses_2d'] if include_poses else [])
            assert topics['uwb'][1]['ROS_LOCALHOST_ONLY'] == '0'
            assert topics['imu'][1]['ROS_LOCALHOST_ONLY'] == '1'
            assert topics['livox'][1]['ROS_LOCALHOST_ONLY'] == '1'
            assert topics['uwb'][1]['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
            assert topics['imu'][1]['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
            assert topics['livox'][1].get('RMW_IMPLEMENTATION', '') == radar_rmw
            if not radar_rmw:
                assert 'RMW_IMPLEMENTATION' not in topics['livox'][1]
            with tarfile.open(Path(directory) / f'uwb_imu_livox_v{box}_case{case}.tar.gz') as tar:
                assert len([name for name in tar.getnames() if name.endswith('/metadata.yaml')]) == 3
    print("Livox默认/显式RMW、三盒放行、位置选项、三路数据及打包测试通过；未连接实盒")


if __name__ == "__main__":
    main()
