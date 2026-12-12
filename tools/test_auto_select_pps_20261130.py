#!/usr/bin/env python3
"""验证新原句判定、录制保护和采集前单次双向选源，不操作实际设备。"""
from contextlib import redirect_stdout
import io
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import auto_select_pps_20261130 as tool

RMC = '$GNRMC,061415.00,A,3412.47410239,N,10853.84168839,E,0.005,118.9,301126,3.6,W,A,C*53'
LINE = 'Received GNSS line: ' + RMC + '\n'


class TestSelection(unittest.TestCase):
    def test_source_status_checksum_and_date(self):
        self.assertEqual(tool.valid_rmc(LINE)['utc'], '2026-11-30T06:14:15+00:00')
        payload = RMC[1:].split('*')[0].replace('301126', '311126')
        checksum = 0
        for char in payload.encode(): checksum ^= char
        invalid_date = 'Received GNSS line: $'+payload+f'*{checksum:02X}'
        for line in ['Received UWB GNRMC: '+RMC, LINE.replace(',A,', ',V,'),
                     LINE.replace('*53', '*00'), invalid_date,
                     'Received GNSS line: $GNRMC,,V,,,,,,,,,,N,V*37']:
            self.assertIsNone(tool.valid_rmc(line))

    def run_case(self, mode, fresh=True, recording=False, old_only=False, startup_delayed=False,
                 new_version=False, fix=None, line=LINE, transport=None):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            config, log = root/'params.yaml', root/'gnss.log'
            original = f'node_id: 2\n    pps_source: {mode} # unchanged comment\nuart: /dev/ttyS5\n'
            config.write_text(original)
            log.write_text(LINE if old_only else '')
            driver_checks = 0
            real_sleep = time.sleep

            def run(command, **kwargs):
                nonlocal driver_checks
                if command[0] == 'hostname':
                    return SimpleNamespace(stdout='192.168.1.202 192.168.2.202', returncode=0)
                expression = command[-1]
                if 'bag record' in expression:
                    return SimpleNamespace(stdout='99 ros2 bag record' if recording else '',
                                           returncode=0 if recording else 1)
                if expression == tool.LEAF:
                    driver_checks += 1
                    active = driver_checks == (2 if startup_delayed else 1)
                    return SimpleNamespace(stdout='101' if active else '',
                                           returncode=0 if active else 1)
                return SimpleNamespace(stdout='100', returncode=0)

            def append():
                real_sleep(0.03)
                with log.open('a') as stream:
                    stream.write(line)

            writer = Thread(target=append) if fresh else None
            process = SimpleNamespace(pid=202, poll=lambda: None)
            with patch.multiple(tool, CONFIG=config, LOG=log, OUTPUT=root), \
                 patch.object(tool.subprocess, 'run', side_effect=run), \
                 patch.object(tool.subprocess, 'Popen', return_value=process) as start, \
                 patch.object(tool.os, 'kill') as stop, \
                 patch.object(Path, 'read_bytes', return_value=b'' if new_version else b'Received GNSS line:'), \
                 patch.object(tool, 'wait_for_fix', return_value=fix), \
                 patch.object(tool, 'uwb_env', return_value=transport or {}), \
                 patch.object(tool.time, 'sleep', side_effect=lambda n: real_sleep(min(n, 0.01))), \
                 redirect_stdout(io.StringIO()):
                if writer:
                    writer.start()
                code = tool.main(['-d', '0.15'])
                if transport and start.called:
                    self.assertEqual(start.call_args.kwargs['env'], transport)
                if writer:
                    writer.join()
            return code, original, config.read_text(), len(list(root.glob('*.before_auto_pps0_*'))), \
                start.call_count, stop.call_count, stop.call_args

    def test_switch_once_preserves_other_settings(self):
        code, before, after, backups, starts, stops, stopped = self.run_case(1)
        self.assertEqual((code, backups, starts, stops), (0, 1, 1, 1))
        self.assertEqual(after, before.replace('pps_source: 1', 'pps_source: 0'))
        self.assertEqual(stopped.args, (101, tool.signal.SIGINT))

    def test_already_zero_does_not_restart(self):
        code, before, after, backups, starts, stops, _ = self.run_case(0)
        self.assertEqual((code, backups, starts, stops), (0, 0, 0, 0))
        self.assertEqual(before, after)

    def test_history_is_not_current_signal(self):
        code, before, after, backups, starts, stops, _ = self.run_case(1, fresh=False, old_only=True)
        self.assertEqual((code, backups, starts, stops), (1, 0, 0, 0))
        self.assertEqual(before, after)

    def test_recording_refuses_selection(self):
        code, before, after, backups, starts, stops, _ = self.run_case(1, fresh=False, recording=True)
        self.assertEqual((code, backups, starts, stops), (1, 0, 0, 0))
        self.assertEqual(before, after)

    def test_waits_for_node_during_startup(self):
        code, before, after, backups, starts, stops, _ = self.run_case(0, startup_delayed=True)
        self.assertEqual((code, backups, starts, stops), (0, 0, 0, 0))
        self.assertEqual(before, after)

    def test_new_version_uses_fresh_fix_without_raw_log(self):
        fix = {'sentence': None, 'utc': None, 'source': 'ROS本机有效GNSS定位', 'node_id': 2}
        code, before, after, backups, starts, stops, _ = self.run_case(
            0, fresh=False, new_version=True, fix=fix)
        self.assertEqual((code, backups, starts, stops), (0, 0, 0, 0))
        self.assertEqual(before, after)

    def test_new_version_can_select_zero(self):
        fix = {'sentence': None, 'utc': None, 'source': 'ROS本机有效GNSS定位', 'node_id': 2}
        code, before, after, backups, starts, stops, stopped = self.run_case(
            1, fresh=False, new_version=True, fix=fix)
        self.assertEqual((code, backups, starts, stops), (0, 1, 1, 1))
        self.assertEqual(after, before.replace('pps_source: 1', 'pps_source: 0'))
        self.assertEqual(stopped.args, (101, tool.signal.SIGINT))

    def test_ros_fix_selects_local_source_and_validates_position(self):
        body = 'header:\n  stamp:\n    sec: 123\n    nanosec: 456\nnode_id: 2\nstatus: 0\nlatitude: 34.0\nlongitude: 108.0\naltitude: 400.0\n---\n'
        with patch.object(tool, 'uwb_env', return_value={}), patch.object(tool.subprocess, 'run', return_value=SimpleNamespace(
                stdout=body, returncode=0)) as query:
            result = tool.wait_for_fix('202', time.monotonic()+1)
        self.assertEqual(result['node_id'], 2)
        self.assertEqual(result['header_ns'], 123000000456)
        self.assertIsNone(result['utc'])
        self.assertEqual(query.call_args.args[0][-1], 'm.node_id == 2')
        self.assertIn('timeout', query.call_args.args[0])
        for text in [body.replace('latitude: 34.0', 'latitude: .nan'),
                     body.replace('node_id: 2', 'node_id: 3')]:
            with patch.object(tool, 'uwb_env', return_value={}), patch.object(tool.subprocess, 'run', return_value=SimpleNamespace(
                    stdout=text, returncode=0)):
                self.assertIsNone(tool.wait_for_fix('202', time.monotonic()+1))

    def test_confirmed_no_fix_selects_one(self):
        fix = {'valid': False, 'node_id': 2, 'status': -1}
        code, before, after, backups, starts, stops, _ = self.run_case(
            0, fresh=False, new_version=True, fix=fix)
        self.assertEqual((code, backups, starts, stops), (0, 1, 1, 1))
        self.assertEqual(after, before.replace('pps_source: 0', 'pps_source: 1'))

    def test_no_fix_already_one_keeps_node(self):
        code, before, after, backups, starts, stops, _ = self.run_case(
            1, fresh=False, new_version=True, fix={'valid': False})
        self.assertEqual((code, backups, starts, stops), (0, 0, 0, 0))
        self.assertEqual(before, after)

    def test_silent_gnss_does_not_masquerade_as_no_fix(self):
        code, before, after, backups, starts, stops, _ = self.run_case(
            0, fresh=False, new_version=True)
        self.assertEqual((code, backups, starts, stops), (1, 0, 0, 0))
        self.assertEqual(before, after)

    def test_raw_invalid_rmc_selects_one(self):
        invalid = 'Received GNSS line: $GNRMC,,V,,,,,,,,,,N,V*37\n'
        self.assertFalse(tool.valid_rmc(invalid, include_invalid=True)['valid'])
        code, before, after, backups, starts, stops, _ = self.run_case(0, line=invalid)
        self.assertEqual((code, backups, starts, stops), (0, 1, 1, 1))
        self.assertEqual(after, before.replace('pps_source: 0', 'pps_source: 1'))

    def test_fix_wins_over_initial_no_fix_in_observation_window(self):
        body = 'header:\n  stamp:\n    sec: 123\n    nanosec: 456\nnode_id: 2\nstatus: 0\nlatitude: 34.0\nlongitude: 108.0\naltitude: 400.0\n---\n'
        invalid = body.replace('status: 0', 'status: -1')
        for text, expected in [(invalid, False), (invalid+body, True)]:
            with patch.object(tool, 'uwb_env', return_value={}), patch.object(tool.subprocess, 'run', return_value=SimpleNamespace(stdout=text, returncode=124)):
                self.assertEqual(tool.wait_for_fix('202', time.monotonic()+1)['valid'], expected)

    def test_both_switches_preserve_driver_transport(self):
        transport = {'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                     'FASTRTPS_DEFAULT_PROFILES_FILE': '/mesh.xml'}
        for mode, fix in [(1, {'valid': True}), (0, {'valid': False})]:
            result = self.run_case(mode, fresh=False, new_version=True, fix=fix, transport=transport)
            self.assertEqual(result[0], 0)
            self.assertEqual(result[4], 1)


if __name__ == '__main__':
    unittest.main()
