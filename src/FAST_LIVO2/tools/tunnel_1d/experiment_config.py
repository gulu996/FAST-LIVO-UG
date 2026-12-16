"""Translate the site YAML to the existing dual-anchor experiment contract."""
import argparse
import json
import math
from pathlib import Path

import yaml


PROJECT = Path(__file__).resolve().parents[2]
SITE_CONFIG = PROJECT / 'config/mid360.yaml'
HISTORICAL_CONFIG = PROJECT / 'config/experiments/uwb3_corridor_20261129.json'
TIME_LABEL = 'UWB3_RELATIVE_LIVOX_ZERO_SHIFT_TIME_UNVERIFIED'


def number(value, name, minimum=-math.inf, strictly=False):
    if type(value) not in (int, float) or not math.isfinite(value) or (
            value <= minimum if strictly else value < minimum):
        raise ValueError(f'invalid {name}: {value!r}')
    return float(value)


GRAPH_LAG_S = 20.  # scalar_graph.cpp kLag


def baseline_config(settings):
    options = dict(mode='short_baseline', distance_m=2., time_s=2., fallback='coast',
                   output='auto', rate_mps=.25, deadband_m=.002)
    if not isinstance(settings, dict) or settings.keys()-options.keys():
        raise ValueError('invalid baseline options')
    options.update(settings)
    if (options['mode'] not in ('short_baseline', 'long_baseline_dist', 'long_baseline_time')
            or options['fallback'] not in ('coast', 'short_baseline')
            or options['output'] not in ('auto', 'legacy', 'smooth')):
        raise ValueError('invalid baseline mode, fallback or output')
    for key in ('distance_m', 'time_s', 'rate_mps', 'deadband_m'):
        options[key] = number(options[key], 'baseline.'+key, 0., key != 'deadband_m')
    if options['time_s'] >= GRAPH_LAG_S:
        raise ValueError('baseline.time_s must be below graph lag')
    return options


def load_config(path, mode=None):
    path = Path(path)
    if path.suffix.lower() == '.json':
        config = json.loads(path.read_text())
    else:
        config = site_config(yaml.safe_load(path.read_text())['uwb_tunnel_1d'])
    config['baseline'] = baseline_config(config.get('baseline', {}))
    if mode:
        config['alignment_mode'] = mode
    config['config_path'] = str(path.resolve())
    if config['alignment_mode'] not in ('fixed_transform', 'online_initialize', 'corridor_parallel'):
        raise ValueError('invalid alignment_mode')
    if config['alignment_mode'] == 'fixed_transform' and not {
            'yaw_livo_from_uwb_deg', 'translation_livo_from_uwb_m'} <= config.keys():
        raise ValueError('fixed_transform requires an explicit historical JSON configuration')
    return config


def historical_setting(config, key):
    if key in config:
        return config[key]
    # Old external JSONs predate the explicit archive-only gates.
    return json.loads(HISTORICAL_CONFIG.read_text())[key]


def site_config(site):
    length = number(site['baseline_m'], 'baseline_m', 0, True)
    body_arm = site['tag_arm_body_m']
    if len(body_arm) != 3:
        raise ValueError('tag_arm_body_m requires three IMU-axis components')
    arm = [number(v, 'tag_arm_body_m') for v in body_arm]
    anchors, biases = [], []
    for station, s in ((1, 0.), (2, length)):
        measured = site[f'id{station}']
        height = number(measured['height_m'], f'id{station}.height_m')
        biases.append(number(measured['bias_m'], f'id{station}.bias_m'))
        los = measured['los']
        if los == 'full_span':
            los = [[0., length]]
        if not isinstance(los, list) or not los or any(
                not isinstance(interval, list) or len(interval) != 2 or not 0 <= number(interval[0], 'LOS start') <
                number(interval[1], 'LOS end') <= length for interval in los):
            raise ValueError(f'id{station}.los requires full_span or nonempty intervals inside [0, baseline_m]')
        anchors.append(dict(id=station, s=s, position=[s, 0., height], los_s=los))
    if not any(max(lo1, lo2) < min(hi1, hi2) for lo1, hi1 in anchors[0]['los_s']
               for lo2, hi2 in anchors[1]['los_s']):
        raise ValueError('ID1/ID2 LOS intervals do not overlap')
    alignment = dict(site['online_alignment'])
    for key, positive in (('tag_height_above_floor_m', True), ('initial_floor_z_m', False),
                          ('height_uncertainty_m', True)):
        alignment[key] = number(site[key], key, 0 if positive else -math.inf, positive)
    options = dict(site['selection'], max_cross_track_m=number(site['half_width_m'], 'half_width_m', 0, True))
    speed = number(options['max_transport_speed_mps'], 'max_transport_speed_mps', 0, True)
    motion_bounds = {key: number(site['motion'][key], key, 0.)
                     for key in ('speed_uncertainty_mps', 'acceleration_bound_mps2')}
    ranging = dict(sigma_m=number(site['range_sigma_m'], 'range_sigma_m', 0, True),
                   floor_variation_m=number(site['floor_variation_m'], 'floor_variation_m', 0))
    if 'device_range_m' in site:
        low, high = site['device_range_m']
        low = number(low, 'device_range_m minimum', 0, True)
        high = number(high, 'device_range_m maximum', low, True)
        ranging['device_range_m'] = [low, high]
    parallel = dict(site['corridor_parallel'])
    motion = number(parallel['min_motion_m'], 'min_motion_m', 0, True)
    margin = number(options['hysteresis_m'], 'hysteresis_m', 0, True)
    if motion >= length-2*margin:
        raise ValueError('min_motion_m must fit between the two station exclusion bands')
    if number(parallel['motion_timeout_s'], 'motion_timeout_s', 0, True)*speed <= motion:
        raise ValueError('min_motion_m cannot fit the configured speed and motion timeout')
    graph = {k: number(site['graph'][k], f'graph.{k}', 0, True)
             for k in ('nis_limit', 'huber_k', 'max_residual_m')}
    return dict(alignment_mode=site['alignment_mode'], centerline=[[0., 0., 0.], [length, 0., 0.]],
                anchors=anchors, candidate_bias_m=biases, tag_arm_body_m=arm, online_alignment=alignment,
                baseline=site.get('baseline', {}), selection=options, ranging=ranging, motion=motion_bounds,
                corridor_parallel=parallel, graph=graph, evidence=TIME_LABEL)


def range_limits(config):
    if 'ranging' not in config:
        # The historic rejection contract is kept with its measured-site archive.
        old = historical_setting(config, 'historical_range_limits_m')
        return dict.fromkeys((1, 2), tuple(old))
    settings, alignment = config['ranging'], config['online_alignment']
    half_width = config['selection']['max_cross_track_m']
    center_z = alignment['initial_floor_z_m'] + alignment['tag_height_above_floor_m']
    dz = settings['floor_variation_m'] + alignment['height_uncertainty_m']
    # The range envelope covers possible measurement positions throughout the LOS interval.
    margin = 3*settings['sigma_m']
    limits = {}
    for anchor, bias in zip(config['anchors'], config['candidate_bias_m']):
        s, z = anchor['s'], anchor['position'][2]
        horizontal_min = min(max(lo-s, s-hi, 0.) for lo, hi in anchor['los_s'])
        horizontal_max = max(abs(end-s) for interval in anchor['los_s'] for end in interval)
        vertical = abs(z-center_z)
        low = math.hypot(horizontal_min, max(0., vertical-dz))-margin
        high = math.sqrt(horizontal_max**2+half_width**2+(vertical+dz)**2)+margin
        if 'device_range_m' in settings:
            raw_low, raw_high = settings['device_range_m']
            low, high = max(low, raw_low-bias), min(high, raw_high-bias)
        if high <= max(0., low):
            raise ValueError(f'ID{anchor["id"]} device range does not cover the configured LOS geometry')
        limits[anchor['id']] = max(0., low), high
    return limits


def describe(config):
    return (f'{config["config_path"]} | mode={config["alignment_mode"]} | '
            f'baseline={config["anchors"][1]["s"]} m | '
            f'factor={config["baseline"]} | '
            f'anchor heights={[a["position"][2] for a in config["anchors"]]} m | '
            f'IMU->TAG={config["tag_arm_body_m"]} m | raw-minus-bias={config["candidate_bias_m"]} m | '
            f'platform TAG ceiling={config.get("selection", {}).get("max_transport_speed_mps", "legacy")} m/s')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('config', type=Path)
    cli.add_argument('mode', nargs='?')
    args = cli.parse_args()
    try:
        config = load_config(args.config, args.mode)
        print(describe(config))
    except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as error:
        cli.error(str(error))
