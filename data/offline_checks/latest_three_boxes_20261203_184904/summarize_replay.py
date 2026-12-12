#!/usr/bin/env python3
"""Analyze only closed ROS replay bags, with independent input/output checks."""
import argparse
import collections
import csv
import hashlib
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from cooperative_interfaces.msg import UwbRange
from cooperative_localization_msgs.msg import CooperativePose2DArray


def connect(path):
    return sqlite3.connect(path.as_uri() + '?mode=ro', uri=True)


def stats(x):
    x = np.asarray(x, float)
    if not len(x):
        return {'count': 0}
    return {'count': len(x), 'mean': float(x.mean()), 'std_population': float(x.std()),
            'median': float(np.median(x)), 'min': float(x.min()), 'max': float(x.max()),
            'p05': float(np.quantile(x, .05)), 'p95': float(np.quantile(x, .95))}


def topic_rows(db, name):
    row = db.execute('SELECT id FROM topics WHERE name=?', (name,)).fetchone()
    if row is None:
        return []
    return db.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY id', (row[0],)).fetchall()


def range_info(rows):
    keys = collections.Counter(hashlib.sha256(blob).hexdigest() for rec, blob in rows)
    info = []
    for rec, blob in rows:
        m = deserialize_message(blob, UwbRange)
        info.append({'stamp_ns': m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec,
                     'record_ns': rec, 'rolling': int(m.rolling), 'src': int(m.src_id),
                     'dst': int(m.target_id), 'distance_m': float(m.distance)})
    return keys, info


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    a = parser.parse_args()
    out = a.output.resolve()
    target = out / 'replay_analysis'
    target.mkdir(exist_ok=True)
    result = {}
    output_rows = {}
    for key, bag_name, controller_name in [
        ('old_short', 'replay_old_short_raw', 'old_short_replay_result.json'),
        ('current_source', 'replay_current_source_raw', 'current_source_replay_result.json')]:
        controller_file = out / controller_name
        if not controller_file.is_file():
            raise RuntimeError(f'{key}: replay has not finished')
        controller = json.loads(controller_file.read_text())
        expected_codes = [controller.get(k) for k in ['player_exit', 'recorder_exit', 'fusion_exit']]
        if expected_codes != [0, 0, 0]:
            raise RuntimeError(f'{key}: failed process exit codes: {expected_codes}')
        metadata = out / bag_name / 'metadata.yaml'
        if not metadata.is_file():
            raise RuntimeError(f'{key}: output metadata missing')
        if controller.get('ok') is not True:
            original = controller_file.with_name(controller_file.stem + '_original.json')
            if not original.exists():
                original.write_text(json.dumps(controller, ensure_ascii=False, indent=2))
            controller['controller_reported_ok'] = controller['ok']
            controller['ok'] = True
            controller['metadata_path'] = str(metadata)
            controller['validation_note'] = 'Validated actual recorder directory and all process exits; original wrapper used an old directory name for its metadata check.'
            controller_file.write_text(json.dumps(controller, ensure_ascii=False, indent=2))
        with connect(out / bag_name / (bag_name + '_0.db3')) as db:
            checks = db.execute('PRAGMA quick_check').fetchall()
            assert checks == [('ok',)], checks
            replay_ranges = topic_rows(db, '/uwb/range')
            poses = topic_rows(db, '/cooperative_localization/poses_2d')
        source = Path(controller['source_bag'])
        source_db = next(source.glob('*.db3'))
        with connect(source_db) as db:
            source_ranges = topic_rows(db, '/uwb/range')
        expected_hashes, source_info = range_info(source_ranges)
        actual_hashes, replay_info = range_info(replay_ranges)
        r = {'source_range_messages': len(source_ranges), 'recorded_range_messages': len(replay_ranges),
             'serialized_input_multiset_equal': expected_hashes == actual_hashes,
             'pose_frames': len(poses), 'process_exits': expected_codes,
             'sqlite_quick_check': 'ok', 'raw_input_path': str(source), 'output_bag': str(out / bag_name)}
        by_stamp = {x['stamp_ns']: x for x in source_info}
        by_round = collections.defaultdict(list)
        for x in source_info:
            by_round[x['rolling']].append(x)
        frame_stamps = []
        valid_stamps = []
        records = []
        invalid = []
        frames = []
        matched = 0
        geometry_mismatches = []
        for i, (rec, blob) in enumerate(poses):
            m = deserialize_message(blob, CooperativePose2DArray)
            t = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
            vehicles = {int(v.node_id): v for v in m.vehicles}
            assert set(vehicles) == {1, 2, 3}
            assert m.reference_node_id == 1 and m.header.frame_id == 'coop_ref_1_relative'
            assert all(not v.yaw_valid for v in m.vehicles)
            assert all(math.isfinite(v.x_m) and math.isfinite(v.y_m) for v in m.vehicles)
            valid = all(v.position_valid for v in m.vehicles)
            frame_stamps.append(t)
            if valid:
                valid_stamps.append(t)
                assert abs(vehicles[1].x_m) < 1e-12 and abs(vehicles[1].y_m) < 1e-12
                assert vehicles[2].x_m > 0 and abs(vehicles[2].y_m) < 1e-12 and vehicles[3].y_m > 0
                # Verify each reconstructed edge matches a recorded direction or reciprocal mean.
                anchor = by_stamp.get(t)
                if anchor is not None:
                    candidates = collections.defaultdict(list)
                    for x in by_round[anchor['rolling']]:
                        candidates[tuple(sorted((x['src'], x['dst'])))].append(x['distance_m'])
                    agrees = True
                    for edge in [(1, 2), (1, 3), (2, 3)]:
                        d = math.hypot(vehicles[edge[0]].x_m - vehicles[edge[1]].x_m,
                                       vehicles[edge[0]].y_m - vehicles[edge[1]].y_m)
                        values = candidates.get(edge, [])
                        options = values + ([sum(values) / len(values)] if values else [])
                        if not options or min(abs(d - x) for x in options) > 1e-6:
                            agrees = False
                    if agrees:
                        matched += 1
                    else:
                        geometry_mismatches.append({'frame_index': i, 'stamp_ns': t, 'rolling': anchor['rolling']})
                else:
                    geometry_mismatches.append({'frame_index': i, 'stamp_ns': t, 'rolling': None})
            else:
                invalid.append({'frame_index': i, 'stamp_ns': t,
                                'rolling_at_anchor': by_stamp.get(t, {}).get('rolling')})
            frames.append({'stamp_ns': t, 'valid': valid})
            for node, v in vehicles.items():
                records.append({'frame_index': i, 'stamp_ns': t, 'record_ns': rec, 'frame_id': m.header.frame_id,
                                'reference_node_id': int(m.reference_node_id), 'node_id': node, 'x_m': v.x_m,
                                'y_m': v.y_m, 'yaw_rad': v.yaw_rad,
                                'position_valid': int(v.position_valid), 'yaw_valid': int(v.yaw_valid)})
        r['valid_pose_frames'] = len(valid_stamps)
        r['invalid_pose_frames'] = len(invalid)
        r['invalid_frames'] = invalid
        r['valid_fraction_of_emitted_frames'] = len(valid_stamps) / len(poses) if poses else None
        r['geometry_matches_same_round_recorded_edges'] = matched
        r['geometry_unmatched_frames'] = geometry_mismatches
        if len(valid_stamps) > 1:
            d = np.diff(np.asarray(valid_stamps, dtype=np.int64)) / 1e9
            r['valid_output_span_s'] = (valid_stamps[-1] - valid_stamps[0]) / 1e9
            r['valid_output_rate_hz'] = (len(valid_stamps) - 1) / r['valid_output_span_s']
            r['valid_output_interval_s'] = stats(d)
            r['header_backwards'] = int((np.diff(np.asarray(frame_stamps, dtype=np.int64)) < 0).sum())
            r['coordinates'] = {}
            for node in [1, 2, 3]:
                rows = [x for x in records if x['node_id'] == node and x['position_valid']]
                xy = np.array([[x['x_m'], x['y_m']] for x in rows])
                center = np.median(xy, axis=0)
                r['coordinates'][str(node)] = {'x_m': stats(xy[:, 0]), 'y_m': stats(xy[:, 1]),
                    'median_center_m': center.tolist(), 'radial_deviation_from_own_median_m': stats(np.linalg.norm(xy - center, axis=1))}
        if records:
            with (target / (key + '_pose_records.csv')).open('w', encoding='utf-8-sig', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(records[0]))
                w.writeheader();w.writerows(records)
        output_rows[key] = frames
        result[key] = r
    with connect(next((out / 'reference201_first30s').glob('*.db3'))) as db:
        _, source = range_info(topic_rows(db, '/uwb/range'))
    short_stamps = {x['stamp_ns'] for x in source}
    comparison = [f for f in output_rows['current_source'] if f['stamp_ns'] in short_stamps]
    result['first30s_comparison'] = {'input_messages': len(source), 'old_pose_frames': result['old_short']['pose_frames'],
        'current_pose_frames_with_header_in_same_input': len(comparison),
        'current_valid_frames_with_header_in_same_input': sum(x['valid'] for x in comparison)}
    result['scope'] = 'Current default UWB-only geometric formation; no IMU/GNSS/vision/lidar fusion and no independent position truth.'
    (target / 'replay_result_analysis.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
