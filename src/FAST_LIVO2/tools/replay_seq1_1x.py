#!/usr/bin/env python3
"""Noetic frontend-only A/B. Run after sourcing catkin_ws/devel/setup.bash."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import socket
import subprocess as sp
import sys
import tempfile
import time

import numpy as np
import rosbag
import yaml
from calibrate_uwb_ranges import rotate_vectors

ROOT = Path(__file__).resolve().parents[1]
DATA = Path('/media/gulu/一只吱吱吱/Dataset')
RTK = Path(os.environ.get('RTK_ROS1', DATA / 'RTK-SLAM/ros1'))
TRUTH = (RTK if (RTK / 'rtk-slam-eval').is_dir() else RTK.parent) / 'rtk-slam-eval/ground_truth'
RAW = '/backend/livo_odom_raw'
ROS = Path('/opt/ros/noetic/lib')


def residuals(x, y, fit):
    """Rigid SE(3), no scale. Fit all or fit the first three and score the rest."""
    a, b = x[:fit], y[:fit]
    if min(np.linalg.matrix_rank(v - v.mean(0)) for v in (a, b)) < 2:
        return None
    u, _, vt = np.linalg.svd((a - a.mean(0)).T @ (b - b.mean(0)))
    r = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    return (x - a.mean(0)) @ r + b.mean(0) - y


def rmse(x, y, fit):
    errors = residuals(x, y, fit)
    if errors is None:
        return None
    return float(np.sqrt(np.mean(np.sum(errors[fit:] ** 2, axis=1))))


def score(traj, truth):
    t, p = traj[:, 0], traj[:, 1:4]
    if not np.isfinite(traj).all() or not (np.diff(t) > 0).all():
        raise ValueError('invalid raw trajectory')
    segment = {}
    viral = truth.name == 'spms_01_ground_truth.csv'
    if truth.suffix == '.csv' and not viral:
        with truth.open() as f:
            points = sorted(csv.DictReader(f), key=lambda row: float(row['timestamp']))
            gt = np.array([[float(row[k]) for k in ('timestamp', 'easting', 'northing', 'height')]
                           for row in points])
        if not np.isfinite(gt).all() or len(gt) <= 3:
            raise ValueError('incomplete checkpoint truth')
        # RTK-SLAM IMU to surveyed base, nearest online sample within 2 s.
        q = traj[:, 4:8]
        base = p + rotate_vectors(q / np.linalg.norm(q, axis=1)[:, None], [-.073, -.023, -.172])
        idx = np.array([np.abs(t - stamp).argmin() for stamp in gt[:, 0]])
        if gt[0, 0] < t[0] or gt[-1, 0] > t[-1] or np.max(abs(t[idx] - gt[:, 0])) > 2:
            raise ValueError('incomplete checkpoint coverage')
        x, y = base[idx], gt[:, 1:]
        if truth.stem == 'stadtgarten_seq2':
            ids = [row['point_id'] for row in points]
            a, b = ids.index('TS012'), ids.index('TS013')
            if len(x) != 19 or b != a + 1:
                raise ValueError('unexpected checkpoint set')
            # Fix alignment before crossing the segment, then difference residual vectors.
            e = residuals(x, y, b)
            segment = dict(prefix_rmse_m=rmse(x[:b], y[:b], None),
                           TS012_TS013_xy_m=float(np.linalg.norm((e[b] - e[a])[:2])),
                           TS012_TS013_z_m=float(abs(e[b, 2] - e[a, 2])),
                           TS013_xy_m=float(np.linalg.norm(e[b, :2])))
    else:
        # Continuous ground truth, with the NTU IMU-to-prism offset.
        if viral:
            gt = np.loadtxt(truth, delimiter=',', skiprows=1, usecols=(2, 3, 4, 5))
            gt[:, 0] *= 1e-9
            q = traj[:, 4:8]
            p = p + rotate_vectors(q / np.linalg.norm(q, axis=1)[:, None], [-.293656, -.012288, -.273095])
        else:
            gt = np.loadtxt(truth)[:, :4]
        gt = gt[np.unique(gt[:, 0], return_index=True)[1]]
        overlap = gt[(gt[:, 0] >= t[0]) & (gt[:, 0] <= t[-1])]
        i = t.searchsorted(overlap[:, 0])
        if np.any((t[i] != overlap[:, 0]) & (t[i] - t[np.maximum(0, i-1)] > .25)):
            raise ValueError('gap in interpolation support')
        x = np.column_stack([np.interp(overlap[:, 0], t, col) for col in p.T])
        y = overlap[:, 1:]
    if len(x) <= 3 or not np.isfinite(y).all():
        raise ValueError('insufficient or invalid truth')
    full = rmse(x, y, None)
    if full is None:
        raise ValueError('degenerate full alignment')
    holdout = rmse(x, y, 3)
    return dict(matched=len(x), total=len(gt), rmse_3d_m=full, holdout_rmse_m=holdout,
                holdout_status='DEGENERATE_FIRST_THREE' if holdout is None else 'OK', **segment)


def build(src, out):
    with (out / 'build.log').open('w') as log:
        sp.run(['cmake', '-S', src, '-B', out / 'build', '-DCMAKE_BUILD_TYPE=Release',
                '-DCATKIN_DEVEL_PREFIX=' + str(out / 'devel')], check=True, stdout=log, stderr=log)
        sp.run(['cmake', '--build', out / 'build', '--target', 'fastlivo_mapping', '-j2'],
               check=True, stdout=log, stderr=log)
    return out / 'devel/lib'


def replay(lib, directory, bag, config, camera, result, guard=None):
    common = yaml.safe_load(config.read_text())['common']
    images = bool(common.get('img_en', 1))
    image = common['img_topic']
    with rosbag.Bag(str(bag)) as data:
        info = data.get_type_and_topic_info().topics
        raw_image = image in info and info[image].msg_type == 'sensor_msgs/Image'
        topics = [common['lid_topic'], common['imu_topic'], image if raw_image else image + '/compressed']
        types = [info[k].msg_type for k in topics]
        if raw_image:
            if types != ['sensor_msgs/PointCloud2', 'sensor_msgs/Imu', 'sensor_msgs/Image']:
                raise ValueError(types)
        elif types[0] not in ('livox_ros_driver/CustomMsg', 'livox_ros_driver2/CustomMsg') or \
                types[1:] != ['sensor_msgs/Imu', 'sensor_msgs/CompressedImage']:
            raise ValueError(types)
        expected = [info[k].message_count for k in topics]
        duration = data.get_end_time() - data.get_start_time()
        limit = []
        # Some recordings continue with LiDAR alone after IMU ends. Keep the
        # entire synchronized interval and check every indexed input in it.
        indexes = {c.topic: data._connection_indexes[c.id] for c in data._get_connections(topics)}
        if any(len(indexes[k]) != n for k, n in zip(topics, expected)):
            raise ValueError('ambiguous topic connections')
        begin = min(v[0].time.to_nsec() for v in data._connection_indexes.values() if v)
        end = min(v[-1].time.to_nsec() for v in indexes.values())
        if data.get_end_time() - end * 1e-9 > 2:
            duration = (end - begin) * 1e-9 + 1e-6  # include last sample across float rounding
            limit = ['--duration', str(duration)]
            result.update(full_counts=expected, synchronized_duration_s=duration)
            expected = [sum(e.time.to_nsec() <= end for e in indexes[k]) for k in topics]
    # Keep the same synchronized interval for the control. ONLY_LIO has no image subscriber.
    if not images:
        topics = topics[:2]
        expected[2] = 0
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    env = dict(os.environ, ROS_MASTER_URI=f'http://127.0.0.1:{port}', ROS_IP='127.0.0.1',
               ROS_HOSTNAME='127.0.0.1', ROS_HOME=str(directory / 'ros'), OMP_NUM_THREADS='4')
    env.pop('IMU_TIME_PROBE', None)
    processes = []

    def start(name, args, **extra):
        with (directory / (name + '.log')).open('w') as log:
            child = sp.Popen(args, env=dict(env, **extra), stdout=log, stderr=log, start_new_session=True)
        processes.append(child)
        return child

    try:
        core = start('core', ['roscore', '-p', str(port)])
        for _ in range(40):
            if core.poll() is not None:
                raise RuntimeError('private roscore exited')
            if sp.run(['rosparam', 'list'], env=env, capture_output=True).returncode == 0:
                break
            time.sleep(.2)
        else:
            raise RuntimeError('private roscore timeout')
        overrides = [] if guard is None else [
            ['set', '/lio_degeneracy/enable_state_intervention', str(guard).lower()]]
        for args in (['load', config], ['load', camera, '/laserMapping'],
                     ['set', '/laserMapping/save_path', directory], ['set', '/use_sim_time', 'true'],
                     ['set', '/gnss_fusion/enable', 'false'], ['set', '/uwb/input_mode', 'disabled'],
                     ['set', '/pcd_save/save_log_en', 'true'], ['set', '/pcd_save/pcd_save_en', 'false'],
                     ['set', '/udp_report/en', 'false'], *overrides, ['dump', directory / 'params.yaml']):
            sp.run(['rosparam', *args], env=env, check=True)
        if images and not raw_image:
            start('decoder', [ROS / 'image_transport/republish', 'compressed', 'in:=' + image, 'raw', 'out:=' + image])
        start('record', [ROS / 'rosbag/record', '-O', directory / 'raw.bag', RAW, RAW + '/diagnostics'])
        start('mapper', [lib / 'fast_livo/fastlivo_mapping'],
              LD_LIBRARY_PATH=str(lib) + ':' + env['LD_LIBRARY_PATH'])
        sp.run(['rostopic', 'echo', '-n', '1', '/fast_livo/subscribers_ready'], env=env, check=True, timeout=45)
        player = start('play', ['rosbag', 'play', '--clock', '--delay=2', '--queue=10000', '-r', '1.0',
                                '--wait-for-subscribers', '--quiet', *limit, bag, '--topics', *topics])
        deadline = time.monotonic() + duration + 90
        while player.poll() is None:
            if time.monotonic() > deadline or any(p.poll() is not None for p in processes[:-1]):
                raise RuntimeError('replay timeout or early node exit')
            time.sleep(1)
        if player.returncode:
            raise RuntimeError('rosbag play failed')
        time.sleep(6)
        if any(p.poll() is not None for p in processes[:-1]):
            raise RuntimeError('node exited before shutdown')
    finally:
        for child in reversed(processes):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=30)
                except sp.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=15)
    counts, = directory.glob('*/runtime_event_counts.csv')
    with counts.open() as f:
        row = list(csv.DictReader(f))[-1]
    received = [int(row[k + '_received']) for k in ('lidar', 'imu', 'image')]
    result.update(expected=expected, received=received, lio_rejected=int(row['lio_rejected']),
                  lio_attempted=int(row['lio_attempted']), overflow=int(row['buffer_overflow']),
                  final=int(row['final']))
    if (result['final'] != 1 or result['overflow'] or received != expected or
            not result['lio_attempted'] or bool(int(row['image_processed'])) != images or
            (not images and int(row['vio_attempted'])) or
            int(row['lio_committed']) + result['lio_rejected'] != result['lio_attempted']):
        raise ValueError('input integrity or final snapshot failed')
    if guard is not None:
        mode = 'enforce' if guard else 'off'
        with (directory / 'mapper.log').open(errors='replace') as log:
            cfg = next(line for line in log if '[LIO_GUARD_CONFIG]' in line)
        if 'direction_mode=' + mode not in cfg or 'map_mode=' + mode not in cfg:
            raise ValueError('unexpected effective guard mode')
        with counts.with_name('lio_degeneracy.csv').open() as f:
            frames = list(csv.DictReader(f))
        if len(frames) != result['lio_attempted']:
            raise ValueError('incomplete diagnostics')
        for key in ('is_degenerate', 'direction_conflict', 'state_intervention_applied', 'map_frozen'):
            result[key] = sum(int(frame[key]) for frame in frames)
        with counts.with_name('lio_frame_transaction.csv').open() as f:
            transactions = list(csv.DictReader(f))
        if len(frames) != len(transactions) or any(
                d['frame_id'] != v['frame_id'] or (int(d['map_frozen']) and int(v['map_inserted']))
                for d, v in zip(frames, transactions)):
            raise ValueError('map freeze contract failed')
    rows = []
    with rosbag.Bag(str(directory / 'raw.bag')) as recorded:
        for _, msg, _ in recorded.read_messages(topics=[RAW]):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            rows.append([msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    np.savetxt(directory / 'raw.tum', rows, fmt='%.12f')
    if not rows or rows[-1][0] - rows[0][0] < duration - 2 or int(row.get('lio_hold_active', 0)):
        raise ValueError('incomplete online trajectory')
    return np.array(rows)


def main():
    if sys.argv[1:] == ['--self-test']:
        x = np.vstack((np.eye(3), np.zeros(3)))
        y = x[:, [1, 2, 0]] + 10
        assert rmse(x, y, None) < 1e-10
        y[-1, 0] += 2
        assert abs(rmse(x, y, 3) - 2) < 1e-10
        assert rmse(x, np.zeros_like(x), 3) is None
        print('SE3 and holdout checks passed')
        return
    parser = argparse.ArgumentParser()
    parser.add_argument('--slip-ab', action='store_true', help='use the same built workspace frontend, off then on')
    parser.add_argument('sequences', nargs='*')
    args = parser.parse_args()
    cases = []
    for name in ('stadtgarten_seq2' if args.slip_ab else 'stadtgarten_seq1', 'construction_seq1', 'construction_seq2'):
        cases.append((name, RTK / f'{name}.bag',
                      TRUTH / f'{name}.csv',
                      ROOT / 'config/rtk_slam_dataset/ours.yaml', ROOT / 'config/rtk_slam_dataset/camera.yaml'))
    cases.append(('Dark02', DATA / 'M3DGR/Dark02/Dark02.bag', DATA / 'M3DGR/Dark02/Dark02.txt',
                  ROOT / 'config/m3dgr/mid360.yaml', ROOT / 'config/m3dgr/camera_pinhole_mid360.yaml'))
    if args.slip_ab:
        ntu = Path(os.environ.get('NTU_CONFIG_DIR', ROOT / 'config/ntu_viral'))
        ntu_cam = ntu / 'camera_ntu_viral.yaml'
        if not ntu_cam.is_file():
            ntu_cam = ntu / 'ntu_camera.yaml'
        cases.append(('spms_01', DATA / 'NTU-VIRAL/spms_01/spms_01.bag', DATA / 'NTU-VIRAL/spms_01_ground_truth.csv',
                      ntu / 'ntu_viral.yaml', ntu_cam))
    if args.sequences:
        cases = [case for case in cases if case[0] in args.sequences]
        if len(cases) != len(args.sequences):
            parser.error('unknown or duplicate sequence')
    for name, *paths in cases:
        for path in paths:
            if not path.is_file():
                sys.exit(f'Missing {path}')
    out = Path(tempfile.mkdtemp(prefix='slip_1x_' if args.slip_ab else 'seq1_1x_', dir=Path.home() / 'data'))
    print(out, flush=True)
    if args.slip_ab:
        builds = dict.fromkeys(['off', 'on'], ROOT.parents[1] / 'devel/lib')
    else:
        before = out / '1425072'
        before.mkdir()
        archive = sp.check_output(['git', 'archive', '1425072', 'CMakeLists.txt', 'package.xml',
                                   'include', 'src', 'msg'], cwd=ROOT)
        sp.run(['tar', '-x', '-C', before], input=archive, check=True)
        builds = {'1425072': build(before, before), 'working': build(ROOT, out)}
    results = []
    for name, bag, truth, config, camera in cases:
        for version, lib in builds.items():
            directory = out / f'{name}_{version}'
            directory.mkdir()
            row = dict(sequence=name, version=version, rate=1.0)
            try:
                trajectory = replay(lib, directory, bag, config, camera, row, version == 'on' if args.slip_ab else None)
                row.update(score(trajectory, truth))
            except Exception as error:
                row['error'] = repr(error)
            results.append(row)
            print(row, flush=True)
            (out / 'results.json').write_text(json.dumps(results, indent=2, allow_nan=False))
    if any('error' in row for row in results):
        sys.exit('Incomplete comparison; see results.json')


if __name__ == '__main__':
    main()
