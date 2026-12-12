#!/usr/bin/env python3
"""Read-only audit of the latest three-box ROS bags; derived outputs only."""
import argparse
import collections
import csv
import ctypes as ct
import hashlib
import io
import json
import math
from pathlib import Path
import sqlite3
import struct
import time

import numpy as np
from PIL import Image
from rclpy.serialization import deserialize_message
from cooperative_interfaces.msg import UwbRange, GnssPosition
from sensor_msgs.msg import Imu, CompressedImage

ROOT = Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
GROUP = ROOT / 'data/field_support_20261202/static_10min_three_groups/第1组'
LIB = ROOT / 'install/ros2-uwb-online/zju_coop_ros2/lib/libzju_coop.so'


def write_json(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def connection(path):
    db = sqlite3.connect(path.as_uri() + '?mode=ro', uri=True)
    db.execute('PRAGMA query_only=ON')
    return db


def header(blob):
    if blob[:4] != b'\x00\x01\x00\x00':
        raise ValueError('Unsupported CDR encapsulation')
    sec, nano, length = struct.unpack_from('<iII', blob, 4)
    if not 0 <= nano < 1_000_000_000 or length < 1 or 16 + length > len(blob):
        raise ValueError('Invalid Header prefix')
    return sec * 1_000_000_000 + nano, blob[16:15 + length].decode('utf-8'), 16 + length


def imu_values(blob):
    stamp, frame, offset = header(blob)
    aligned = 4 + ((offset - 4 + 7) // 8) * 8
    # Skip orientation and its covariance. Only read instantaneous IMU inputs.
    gyro = struct.unpack_from('<3d', blob, aligned + 32 + 72)
    accel = struct.unpack_from('<3d', blob, aligned + 32 + 72 + 24 + 72)
    return stamp, frame, gyro, accel


def stats(a):
    a = np.asarray(a, dtype=float)
    finite = np.isfinite(a)
    x = a[finite]
    if not len(x):
        return {'count': len(a), 'finite_count': 0}
    return {'count': len(a), 'finite_count': int(finite.sum()),
            'mean': float(x.mean()), 'std_population': float(x.std()),
            'min': float(x.min()), 'p01': float(np.quantile(x, .01)),
            'p05': float(np.quantile(x, .05)), 'median': float(np.median(x)),
            'p95': float(np.quantile(x, .95)), 'p99': float(np.quantile(x, .99)),
            'max': float(x.max())}


def timing(stamps, received):
    t = np.asarray(stamps, dtype=np.int64)
    r = np.asarray(received, dtype=np.int64)
    if not len(t):
        return {'count': 0}
    d = np.diff(t)
    return {'count': len(t), 'first_ns': int(t[0]), 'last_ns': int(t[-1]),
            'minimum_ns': int(t.min()), 'maximum_ns': int(t.max()),
            'span_s': float((t.max() - t.min()) / 1e9),
            'rate_hz': float((len(t) - 1) / ((t[-1] - t[0]) / 1e9)) if t[-1] > t[0] else None,
            'backward': int((d < 0).sum()), 'duplicate': int((d == 0).sum()),
            'zero_stamp': int((t == 0).sum()),
            'dt_ms': stats(d / 1e6), 'dt_over_1_5_ms': int((d > 1_500_000).sum()),
            'dt_over_10_ms': int((d > 10_000_000).sum()),
            'dt_over_100_ms': int((d > 100_000_000).sum()),
            'record_time_backward': int((np.diff(r) < 0).sum())}


def csv_rows(path, fields, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


class Ranges(ct.Structure):
    _fields_ = [('struct_size', ct.c_uint32), ('abi_version', ct.c_uint32),
                ('node_ids', ct.c_uint32 * 3), ('reserved0', ct.c_uint32),
                ('range_01_m', ct.c_double), ('range_02_m', ct.c_double),
                ('range_12_m', ct.c_double), ('minimum_height_m', ct.c_double)]


class Formation(ct.Structure):
    _fields_ = [('struct_size', ct.c_uint32), ('abi_version', ct.c_uint32),
                ('disposition', ct.c_int32), ('reserved0', ct.c_uint32),
                ('node_ids', ct.c_uint32 * 3), ('reserved1', ct.c_uint32),
                ('x_m', ct.c_double * 3), ('y_m', ct.c_double * 3),
                ('twice_area_m2', ct.c_double)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    audit = out / 'quality'
    audit.mkdir(exist_ok=False)
    started = time.time()
    result = {'group': str(GROUP), 'started_unix': started, 'boxes': {},
              'scope': 'Raw angular velocity, acceleration, timing and ranging; AHRS orientation/position/velocity excluded.'}
    own = []
    reference = []
    axis_rows = []
    for box in (201, 202, 203):
        print(f'box {box}: starting', flush=True)
        b = {'streams': {}, 'imu': {}, 'camera_decode_samples': {}}
        for bagname in ('uwb_gnss', 'imu_camera', 'livox'):
            path = GROUP / f'盒{box}/data/{bagname}/{bagname}_0.db3'
            with connection(path) as db:
                topics = db.execute('SELECT id,name,type FROM topics').fetchall()
                counts = dict(db.execute('SELECT topic_id,count(*) FROM messages GROUP BY topic_id'))
                for tid, name, kind in topics:
                    count = counts.get(tid, 0)
                    print(f'box {box}: {name}, n={count}', flush=True)
                    if kind == 'sensor_msgs/msg/Imu' and 'livox' not in name:
                        t = np.empty(count, np.int64)
                        r = np.empty(count, np.int64)
                        v = np.empty((count, 6), float)
                        frames = collections.Counter()
                        verified = 0
                        cov_samples = []
                        for i, (mid, rec, blob) in enumerate(db.execute('SELECT id,timestamp,data FROM messages WHERE topic_id=? ORDER BY id', (tid,))):
                            stamp, frame, gyro, accel = imu_values(blob)
                            t[i], r[i] = stamp, rec
                            v[i, :3], v[i, 3:] = gyro, accel
                            frames[frame] += 1
                            if i < 64 or i == count - 1 or i % 50000 == 0:
                                msg = deserialize_message(blob, Imu)
                                assert stamp == msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                                assert frame == msg.header.frame_id
                                expected = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                                            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
                                assert np.array_equal(v[i], expected, equal_nan=True)
                                cov_samples.append({'angular_all_zero': not any(msg.angular_velocity_covariance),
                                                    'accel_all_zero': not any(msg.linear_acceleration_covariance)})
                                verified += 1
                        b['streams'][name] = {'message_type': kind, **timing(t, r)}
                        b['imu']['cdr_vs_ros_samples_verified'] = verified
                        b['imu']['frame_ids'] = dict(frames)
                        b['imu']['finite_rows'] = int(np.isfinite(v).all(axis=1).sum())
                        b['imu']['covariance_samples'] = {'count': len(cov_samples), 'all_angular_zero': all(x['angular_all_zero'] for x in cov_samples), 'all_accel_zero': all(x['accel_all_zero'] for x in cov_samples)}
                        b['imu']['gyro_norm_rad_s'] = stats(np.linalg.norm(v[:, :3], axis=1))
                        b['imu']['accel_norm_m_s2'] = stats(np.linalg.norm(v[:, 3:], axis=1))
                        names = ['gyro_x_rad_s', 'gyro_y_rad_s', 'gyro_z_rad_s', 'accel_x_m_s2', 'accel_y_m_s2', 'accel_z_m_s2']
                        b['imu']['axes'] = {key: stats(v[:, j]) for j, key in enumerate(names)}
                        for key, s in b['imu']['axes'].items():
                            axis_rows.append({'box': box, 'axis': key, **s})
                        # One-second aggregates are display summaries; all statistics above use all samples.
                        seconds = ((t - t[0]) // 1_000_000_000).astype(int)
                        rows = []
                        for sec in np.unique(seconds):
                            x = v[seconds == sec]
                            row = {'time_s': int(sec), 'sample_count': len(x)}
                            for j, key in enumerate(names):
                                row[key + '_mean'] = float(x[:, j].mean())
                                row[key + '_std'] = float(x[:, j].std())
                            rows.append(row)
                        csv_rows(audit / f'imu_box{box}_one_second.csv', list(rows[0]), rows)
                        # A deterministic display subset, not used to estimate full-record statistics.
                        ids = np.unique(np.linspace(0, count - 1, min(20000, count)).astype(int))
                        np.savez_compressed(audit / f'imu_box{box}_display_samples.npz', t=(t[ids] - t[0]) / 1e9, values=v[ids])
                        del t, r, v
                    elif kind == 'cooperative_interfaces/msg/UwbRange':
                        stamps, received = [], []
                        sources = collections.Counter()
                        for mid, rec, blob in db.execute('SELECT id,timestamp,data FROM messages WHERE topic_id=? ORDER BY id', (tid,)):
                            m = deserialize_message(blob, UwbRange)
                            stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
                            row = {'box': box, 'message_id': mid, 'record_ns': rec, 'stamp_ns': stamp,
                                   'src': int(m.src_id), 'dst': int(m.target_id), 'rolling': int(m.rolling), 'distance_m': float(m.distance)}
                            stamps.append(stamp)
                            received.append(rec)
                            sources[m.src_id] += 1
                            if box == 201:
                                reference.append(row)
                            if m.src_id == box - 200:
                                own.append(row)
                        b['streams'][name] = {'message_type': kind, **timing(stamps, received), 'source_counts': dict(sources)}
                    elif kind == 'cooperative_interfaces/msg/GnssPosition':
                        stamps, received, llh, status, ctypes = [], [], [], [], []
                        for rec, blob in db.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY id', (tid,)):
                            m = deserialize_message(blob, GnssPosition)
                            if m.node_id != box - 200:
                                continue
                            stamps.append(m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec)
                            received.append(rec)
                            llh.append([m.latitude, m.longitude, m.altitude])
                            status.append(int(m.status))
                            ctypes.append(int(m.position_covariance_type))
                        arr = np.asarray(llh)
                        b['streams'][name + ':own'] = {'message_type': kind, **timing(stamps, received),
                            'status_counts': dict(collections.Counter(status)), 'covariance_type_counts': dict(collections.Counter(ctypes)),
                            'finite_positions': int(np.isfinite(arr).all(axis=1).sum()),
                            'unique_latitudes': int(len(np.unique(arr[:, 0]))), 'unique_longitudes': int(len(np.unique(arr[:, 1])))}
                    else:
                        stamps = np.empty(count, np.int64)
                        received = np.empty(count, np.int64)
                        sample_ids = []
                        target_ids = set(np.linspace(0, max(count - 1, 0), min(count, 6)).astype(int))
                        for i, (mid, rec, prefix) in enumerate(db.execute('SELECT id,timestamp,substr(data,1,128) FROM messages WHERE topic_id=? ORDER BY id', (tid,))):
                            stamps[i] = header(prefix)[0]
                            received[i] = rec
                            if i in target_ids:
                                sample_ids.append(mid)
                        b['streams'][name] = {'message_type': kind, **timing(stamps, received)}
                        if kind == 'sensor_msgs/msg/CompressedImage':
                            decoded = []
                            for mid in sample_ids:
                                blob = db.execute('SELECT data FROM messages WHERE id=?', (mid,)).fetchone()[0]
                                m = deserialize_message(blob, CompressedImage)
                                with Image.open(io.BytesIO(bytes(m.data))) as im:
                                    im.load()
                                    decoded.append({'message_id': mid, 'width': im.width, 'height': im.height, 'format': im.format})
                            b['camera_decode_samples'][name] = decoded
                        del stamps, received
            write_json(audit / 'progress.json', {'box': box, 'last_bag': bagname, 'elapsed_s': time.time() - started})
        result['boxes'][str(box)] = b

    # Directed links from the producing box, retaining raw zero/outlier measurements.
    csv_rows(audit / 'own_uwb_records.csv', list(own[0]), own)
    csv_rows(audit / 'reference201_uwb_records.csv', list(reference[0]), reference)
    by_link = collections.defaultdict(list)
    for row in own:
        by_link[(row['src'], row['dst'])].append(row)
    links = {}
    anomalies = []
    for link, rows in sorted(by_link.items()):
        values = np.array([r['distance_m'] for r in rows])
        med = np.median(values)
        bad = (~np.isfinite(values)) | (values <= 0) | (np.abs(values - med) > .5)
        for i in np.flatnonzero(bad):
            anomalies.append(rows[int(i)])
        st = stats(values)
        st.update({'direction': f'{link[0]}->{link[1]}', 'nonpositive': int((values <= 0).sum()),
                   'over_0_5m_from_own_median': int((np.abs(values - med) > .5).sum()),
                   'timing': timing([r['stamp_ns'] for r in rows], [r['record_ns'] for r in rows])})
        links[f'{link[0]}->{link[1]}'] = st
    result['uwb_directed_own'] = links
    result['uwb_outlier_diagnostic_rule'] = 'distance<=0 or |distance - full-link median|>0.5 m; a diagnostic label, not a calibrated NLOS detector'
    result['uwb_diagnostic_outlier_records'] = anomalies
    own_keys = {(r['src'], r['dst'], r['rolling'], r['stamp_ns']) for r in own}
    ref_keys = {(r['src'], r['dst'], r['rolling'], r['stamp_ns']) for r in reference}
    result['reference201_coverage'] = {'own_unique': len(own_keys), 'reference_unique': len(ref_keys),
                                    'matched': len(own_keys & ref_keys), 'own_missing_at_reference': len(own_keys - ref_keys),
                                    'reference_extra': len(ref_keys - own_keys)}
    csv_rows(audit / 'imu_axis_statistics.csv', list(axis_rows[0]), axis_rows)

    # Supplementary SDK replay groups by reported rolling for diagnostic comparison.
    # The actual ROS baseline uses its unmodified time-window grouping separately.
    lib = ct.CDLL(str(LIB))
    lib.zju_coop_three_node_ranges_init.argtypes = [ct.POINTER(Ranges)]
    lib.zju_coop_three_node_formation_init.argtypes = [ct.POINTER(Formation)]
    lib.zju_coop_solve_three_node_formation.argtypes = [ct.POINTER(Ranges), ct.POINTER(Formation)]
    def solve(d):
        r, f = Ranges(), Formation()
        assert lib.zju_coop_three_node_ranges_init(ct.byref(r)) == 0
        assert lib.zju_coop_three_node_formation_init(ct.byref(f)) == 0
        r.node_ids[:] = (1, 2, 3)
        r.range_01_m, r.range_02_m, r.range_12_m = d
        r.minimum_height_m = .001
        assert lib.zju_coop_solve_three_node_formation(ct.byref(r), ct.byref(f)) == 0
        return int(f.disposition), list(f.x_m), list(f.y_m), f.twice_area_m2 / 2
    status, x, y, area = solve([3., 4., 5.])
    assert status == 0 and np.allclose(x, [0, 3, 0]) and np.allclose(y, [0, 0, 4]) and abs(area - 6) < 1e-10
    result['sdk_345_smoke'] = {'ok': True, 'library_sha256': hashlib.sha256(LIB.read_bytes()).hexdigest()}
    epochs = collections.defaultdict(list)
    for row in own:
        epochs[row['rolling']].append(row)
    geo = []
    for rolling, rows in sorted(epochs.items()):
        edges = collections.defaultdict(list)
        for row in rows:
            edges[tuple(sorted([row['src'], row['dst']]))].append(row['distance_m'])
        if not all(edge in edges for edge in [(1, 2), (1, 3), (2, 3)]):
            continue
        d = [float(np.mean(edges[edge])) for edge in [(1, 2), (1, 3), (2, 3)]]
        status, x, y, area = solve(d)
        span = (max(r['stamp_ns'] for r in rows) - min(r['stamp_ns'] for r in rows)) / 1e6
        geo.append({'rolling': rolling, 'stamp_ns': min(r['stamp_ns'] for r in rows), 'message_span_ms': span,
                    'directions': len(rows), 'd12_m': d[0], 'd13_m': d[1], 'd23_m': d[2],
                    'disposition': status, 'node2_x_m': x[1], 'node3_x_m': x[2], 'node3_y_m': y[2], 'area_m2': area})
    csv_rows(audit / 'sdk_own_rolling_geometry.csv', list(geo[0]), geo)
    valid = [r for r in geo if r['disposition'] == 0]
    result['sdk_own_rolling_diagnostic'] = {'complete_edge_epochs': len(geo), 'solved': len(valid),
        'dispositions': dict(collections.Counter(r['disposition'] for r in geo)),
        'measurement_span_ms': stats([r['message_span_ms'] for r in geo]),
        'non_solved_epochs': [r for r in geo if r['disposition'] != 0],
        'coordinate_statistics': {key: stats([r[key] for r in valid]) for key in ['node2_x_m', 'node3_x_m', 'node3_y_m', 'area_m2']}}
    intervals = []
    for box in result['boxes'].values():
        for name, s in box['streams'].items():
            if '/camera_video51/' in name or name == '/uwb/range':
                continue
            if s.get('count'):
                intervals.append((s['minimum_ns'], s['maximum_ns']))
    result['all_expected_streams_numeric_common_span_s'] = (min(x[1] for x in intervals) - max(x[0] for x in intervals)) / 1e9
    result['finished_unix'] = time.time()
    result['elapsed_s'] = time.time() - started
    write_json(audit / 'quality_result.json', result)
    print(json.dumps({'ok': True, 'elapsed_s': result['elapsed_s'], 'own_uwb': len(own), 'diagnostic_outliers': len(anomalies)}), flush=True)


if __name__ == '__main__':
    main()
