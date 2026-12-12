#!/usr/bin/env python3
"""Compare held-out GNSS with three-box cooperative outputs; no GNSS truth claim."""
import argparse
import collections
import csv
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from cooperative_interfaces.msg import GnssPosition
from rclpy.serialization import deserialize_message

ROOT = Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo')
GROUP = ROOT / 'data/field_support_20261202/static_10min_three_groups/第1组'
PRIOR = ROOT / 'data/offline_checks/latest_three_boxes_20261203_184904'
A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)


def ecef(llh):
    lat, lon = np.deg2rad(llh[0]), np.deg2rad(llh[1])
    n = A / np.sqrt(1 - E2 * np.sin(lat) ** 2)
    return np.array([(n + llh[2]) * np.cos(lat) * np.cos(lon),
                     (n + llh[2]) * np.cos(lat) * np.sin(lon),
                     (n * (1 - E2) + llh[2]) * np.sin(lat)])


def rotation(llh):
    p, l = np.deg2rad(llh[:2])
    return np.array([[-np.sin(l), np.cos(l), 0],
                     [-np.sin(p)*np.cos(l), -np.sin(p)*np.sin(l), np.cos(p)],
                     [np.cos(p)*np.cos(l), np.cos(p)*np.sin(l), np.sin(p)]])


def stats(x):
    x = np.asarray(x, dtype=float)
    if not len(x):
        return {'n': 0}
    return {'n': len(x), 'mean': float(x.mean()), 'std_population': float(x.std()),
            'median': float(np.median(x)), 'rms': float(np.sqrt(np.mean(x*x))),
            'p05': float(np.quantile(x, .05)), 'p95': float(np.quantile(x, .95)),
            'min': float(x.min()), 'max': float(x.max())}


def nearest_index(times, t):
    i = int(np.searchsorted(times, t))
    candidates = [j for j in [i - 1, i] if 0 <= j < len(times)]
    return min(candidates, key=lambda j: abs(int(times[j]) - int(t)))


def write_csv(path, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader();w.writerows(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    a = parser.parse_args()
    out = a.output.resolve()
    raw = {}
    covariance = {}
    for box in [201, 202, 203]:
        p = GROUP / f'盒{box}/data/uwb_gnss/uwb_gnss_0.db3'
        db = sqlite3.connect(p.as_uri() + '?mode=ro', uri=True)
        tid = db.execute("SELECT id FROM topics WHERE name='/gnss/fix'").fetchone()[0]
        rows = []
        matrices = []
        for (blob,) in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY id', (tid,)):
            m = deserialize_message(blob, GnssPosition)
            if m.node_id != box - 200:
                continue
            row = {'box': box, 'stamp_ns': m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec,
                   'status': int(m.status), 'lat_deg': float(m.latitude), 'lon_deg': float(m.longitude),
                   'alt_m': float(m.altitude), 'covariance_type': int(m.position_covariance_type)}
            cov = np.array(m.position_covariance).reshape(3, 3)
            for j, label in enumerate(['e', 'n', 'u']):
                row[f'cov_{label}{label}_m2'] = float(cov[j, j])
            rows.append(row);matrices.append(cov)
        db.close()
        raw[box] = rows
        covariance[box] = np.asarray(matrices)
    origin = np.array([raw[201][0][key] for key in ['lat_deg', 'lon_deg', 'alt_m']])
    r, o = rotation(origin), ecef(origin)
    summary = {'gnss_role': 'held-out consistency reference, not an independent surveyed truth',
               'origin_lla': origin.tolist(), 'boxes': {}, 'matching': {'gnss_max_delta_ms': 50, 'uwb_max_delta_ms': 100}}
    for box, rows in raw.items():
        arr = np.array([[x['lat_deg'], x['lon_deg'], x['alt_m']] for x in rows])
        for row, llh in zip(rows, arr):
            enu = r @ (ecef(llh) - o)
            row.update({'east_m': float(enu[0]), 'north_m': float(enu[1]), 'up_m': float(enu[2])})
        lat = float(np.median(arr[:, 0]));lon = float(np.median(arr[:, 1]))
        p = math.radians(lat)
        m = A*(1-E2)/(1-E2*math.sin(p)**2)**1.5
        n = A/math.sqrt(1-E2*math.sin(p)**2)
        dlat = float(np.spacing(np.float32(lat)))
        dlon = float(np.spacing(np.float32(lon)))
        cv = covariance[box]
        summary['boxes'][str(box)] = {
            'count': len(rows), 'status_counts': dict(collections.Counter(x['status'] for x in rows)),
            'covariance_type_counts': dict(collections.Counter(x['covariance_type'] for x in rows)),
            'finite_count': int(np.isfinite(arr).all(axis=1).sum()),
            'lat_unique': np.unique(arr[:, 0]).tolist(), 'lon_unique': np.unique(arr[:, 1]).tolist(),
            'all_lat_exact_float32': bool(np.array_equal(arr[:, 0], arr[:, 0].astype(np.float32).astype(float))),
            'all_lon_exact_float32': bool(np.array_equal(arr[:, 1], arr[:, 1].astype(np.float32).astype(float))),
            'float32_lat_spacing_deg': dlat, 'float32_lon_spacing_deg': dlon,
            'float32_lat_spacing_m': dlat*math.pi/180*m,
            'float32_lon_spacing_m': dlon*math.pi/180*n*math.cos(p),
            'covariance_diagonal_m2': {axis: stats(cv[:, j, j]) for j, axis in enumerate(['e','n','u'])},
            'all_covariance_finite': bool(np.isfinite(cv).all()),
            'all_covariance_zero': bool(np.all(cv == 0)),
            'maximum_covariance_asymmetry': float(np.max(np.abs(cv-cv.transpose(0,2,1))))}
        write_csv(out / f'gnss_box{box}_own_enu.csv', rows)
    # Valid cooperative frames are used without GNSS-based rotation/translation fitting.
    with (PRIOR / 'replay_analysis/current_source_pose_records.csv').open(encoding='utf-8-sig') as f:
        pose_rows = list(csv.DictReader(f))
    frames = collections.defaultdict(dict)
    for row in pose_rows:
        if int(row['position_valid']):
            frames[int(row['frame_index'])][int(row['node_id'])] = row
    poses = []
    for frame in frames.values():
        if set(frame) == {1, 2, 3}:
            poses.append({'stamp_ns': int(frame[1]['stamp_ns']), 'positions': np.array([[float(frame[i]['x_m']), float(frame[i]['y_m'])] for i in [1,2,3]])})
    poses.sort(key=lambda x:x['stamp_ns'])
    pt = np.array([x['stamp_ns'] for x in poses], np.int64)
    times = {box: np.array([x['stamp_ns'] for x in rows], np.int64) for box, rows in raw.items()}
    compared=[];gnss_triads=[]
    first = min(x['stamp_ns'] for rows in raw.values() for x in rows)
    for anchor in raw[201]:
        t=anchor['stamp_ns'];fixes={201:anchor}
        for box in [202,203]:
            j=nearest_index(times[box],t)
            if abs(int(times[box][j])-t) > 50_000_000:
                break
            fixes[box]=raw[box][j]
        if len(fixes)!=3:
            continue
        xyz=np.array([[fixes[b][k] for k in ['east_m','north_m','up_m']] for b in [201,202,203]])
        g={'stamp_ns':t,'time_s':(t-first)/1e9,
           'gnss_span_ms':(max(x['stamp_ns'] for x in fixes.values())-min(x['stamp_ns'] for x in fixes.values()))/1e6}
        for label,(i,j) in {'12':(0,1),'13':(0,2),'23':(1,2)}.items():
            g['gnss_horizontal_'+label+'_m']=float(np.linalg.norm(xyz[i,:2]-xyz[j,:2]))
            g['gnss_slant_'+label+'_m']=float(np.linalg.norm(xyz[i]-xyz[j]))
        gnss_triads.append(g.copy())
        j=nearest_index(pt,t)
        if abs(int(pt[j])-t)>100_000_000:
            continue
        g['uwb_stamp_ns']=int(pt[j]);g['uwb_minus_gnss_time_ms']=(int(pt[j])-t)/1e6
        xy=poses[j]['positions']
        for label,(i,j) in {'12':(0,1),'13':(0,2),'23':(1,2)}.items():
            d=float(np.linalg.norm(xy[i]-xy[j]));g['uwb_'+label+'_m']=d
            g['uwb_minus_gnss_horizontal_'+label+'_m']=d-g['gnss_horizontal_'+label+'_m']
            g['uwb_minus_gnss_slant_'+label+'_m']=d-g['gnss_slant_'+label+'_m']
        compared.append(g)
    write_csv(out/'gnss_matched_triads.csv',gnss_triads)
    write_csv(out/'uwb_vs_gnss_matched.csv',compared)
    summary['matching'].update({'anchor_gnss_count':len(raw[201]),'matched_three_gnss_epochs':len(gnss_triads),
         'matched_uwb_gnss_epochs':len(compared),'actual_gnss_span_ms':stats([r['gnss_span_ms'] for r in gnss_triads]),
         'uwb_minus_gnss_time_ms':stats([r['uwb_minus_gnss_time_ms'] for r in compared])})
    summary['edges']={}
    for edge in ['12','13','23']:
        summary['edges'][edge]={key:stats([row[key+'_'+edge+'_m'] for row in compared]) for key in
            ['uwb','gnss_horizontal','gnss_slant','uwb_minus_gnss_horizontal','uwb_minus_gnss_slant']}
    # A sanity check of WGS84 conversion at the common origin and a nearby point.
    assert np.linalg.norm(r @ (ecef(origin)-o)) == 0
    summary['projection']={'method':'WGS84 geodetic -> ECEF -> fixed common ENU', 'a_m':A,'inverse_flattening':1/F}
    (out/'gnss_comparison.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False))
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
