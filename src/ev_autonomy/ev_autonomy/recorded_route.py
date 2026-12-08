"""Load a short audited recorded path and check physical clearance in its map."""

import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml

from .map_assets import is_lingkar_teknik_manual_v2, read_occupancy


# The six short routes already distributed with Lingkar Teknik share V2's
# coordinates. Recheck their footprints on V2, including between poses.
LINGKAR_TEKNIK_SHORT_ROUTES_SHA256 = (
    '98fe87308678e535ac46e075f250530030b1b958b7b6ba62a07084a25f2fed0d'
)
SGLC_ROUTES_SHA256 = '47618b307b7f65a0598fa58f3dd2e093909db3184469bb82a945b3c6e3f4f3ff'


def wrapped(angle):
    return (angle + np.pi) % (2. * np.pi) - np.pi


def footprint_is_free(grid, origin, resolution, xy, yaw, bounds):
    """Check all grid cells touched by a conservative rectangular footprint."""
    half_cell = resolution / np.sqrt(2.)
    lower, upper = bounds[0] - half_cell, bounds[1] + half_cell
    corners = np.array([(x, y) for x in (lower[0], upper[0]) for y in (lower[1], upper[1])])
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])
    world = corners @ rotation.T + xy
    a, b = np.floor((world.min(axis=0) - origin) / resolution).astype(int)
    d, e = np.floor((world.max(axis=0) - origin) / resolution).astype(int)
    if not (0 <= a <= d < grid.shape[1] and 0 <= b <= e < grid.shape[0]):
        return False
    yy, xx = np.mgrid[b:e + 1, a:d + 1]
    centers = origin + (np.stack((xx, yy), axis=-1) + .5) * resolution
    local = (centers - xy) @ rotation
    mask = ((lower <= local) & (local <= upper)).all(axis=-1)
    return bool(mask.any() and np.all(grid[b:e + 1, a:d + 1][mask] == 0))


def recorded_occupancy(directory):
    """Read the map's grid in the same signed format published by Nav2."""
    pixels, meta = read_occupancy(directory)
    if not ((255 - 254)/255 < meta['free_thresh'] < (255 - 205)/255
            < meta['occupied_thresh'] < 1.):
        raise ValueError('Occupancy thresholds must preserve all three map labels')
    grid = np.select([pixels == 254, pixels == 0], [0, 100], default=-1).astype(np.int8)
    geometry = [float(grid.shape[1]), float(grid.shape[0]), float(meta['resolution']),
                *map(float, meta['origin'][:2])]
    if not np.isfinite(geometry).all() or geometry[2] <= 0.:
        raise ValueError('Invalid recorded map geometry')
    return grid, geometry, Path(directory) / meta['image']


def checked_floor_reference(directory, reference):
    """Require scan-based evidence in the same LiDAR reference frame."""
    directory, reference = Path(directory), Path(reference).resolve()
    primary = yaml.safe_load((directory / 'location.yaml').read_text())
    evidence = yaml.safe_load((reference / 'location.yaml').read_text())
    if (reference == directory.resolve() or evidence.get('gray_floor_preview')
            or 'overhead_preview' in evidence
            or evidence.get('projection_floor_source') != 'reprojected_scan_ground_and_separate_visits'):
        raise ValueError('Expected a separate scan-based floor map')
    for field in ('frame_id', 'saved_map_frame', 'map_from_saved_map_translation', 'source_sha256'):
        if field not in primary or primary[field] != evidence.get(field):
            raise ValueError(f'Floor map does not share recording coordinates: {field}')
    return reference


def load_route_parameters(route_file, route_id, directory, config, floor_reference=None):
    """Return ROS parameters for a short path checked against the exact saved map."""
    occupancy, geometry, image = recorded_occupancy(directory)
    profile = yaml.safe_load((Path(directory) / 'location.yaml').read_text())
    manual_v2 = is_lingkar_teknik_manual_v2(directory, profile)
    checked_grid = occupancy
    extra = {}
    if floor_reference and not manual_v2:
        reference = checked_floor_reference(directory, floor_reference)
        floor, floor_geometry, image = recorded_occupancy(reference)
        if geometry != floor_geometry:
            raise ValueError('Floor map grid geometry differs')
        checked_grid = np.where(floor == 0, occupancy, -1)
        extra = {
            'recorded_floor_map_directory': str(reference),
            'recorded_floor_grid_sha256': hashlib.sha256(floor.tobytes()).hexdigest(),
        }
    route_data = Path(route_file).read_bytes()
    spec = json.loads(route_data)
    legacy_v2_route = (manual_v2 and hashlib.sha256(route_data).hexdigest()
                       == LINGKAR_TEKNIK_SHORT_ROUTES_SHA256)
    if not legacy_v2_route and spec.get('map_sha256') != hashlib.sha256(image.read_bytes()).hexdigest():
        raise ValueError('Recorded route does not match this saved map')
    choices = [r for r in spec.get('routes', []) if r.get('id') == route_id]
    if len(choices) != 1:
        raise ValueError('Select one audited short recorded route by ID')
    part = choices[0]
    gap = part.get('ordered_deviation_m')
    if (part.get('nav2_status') != 4 or part.get('matches_recorded_track_0p5m') is not True
            or type(gap) not in (float, int) or not 0. <= gap <= .5):
        raise ValueError('Recorded route has not passed the offline Nav2 check')
    xy = np.asarray(part['reference_xy_m'], dtype=float)
    if (xy.ndim != 2 or xy.shape[1] != 2 or not 3 <= len(xy) <= 200
            or not np.isfinite(xy).all()):
        raise ValueError('Invalid recorded points')
    increments = np.diff(xy, axis=0)
    step = np.linalg.norm(increments, axis=1)
    length = float(step.sum())
    resolution = geometry[2]
    if not (2.5 <= length <= 3.5 and step.max() <= .55 * resolution):
        raise ValueError('Recorded path must be a densely sampled short segment')
    start, finish = np.deg2rad([part['start_yaw_deg'], part['goal_yaw_deg']])
    direction = math.atan2(*(xy[-1] - xy[0])[::-1])
    keep = step >= .015
    bearings = np.arctan2(increments[keep, 1], increments[keep, 0])
    if (not np.isfinite([start, finish]).all() or not keep.any()
            or np.any(np.abs(wrapped(np.r_[start, finish, bearings] - direction)) > .60)):
        raise ValueError('Recorded path headings are not suitable for a short forward trial')
    yaw = start + wrapped(finish - start) * np.r_[0., np.cumsum(step)] / length

    config = yaml.safe_load(Path(config).read_text())
    layer = config['global_costmap']['global_costmap']['ros__parameters']
    planner = config['planner_server']['ros__parameters']['GridBased']
    if planner['allow_unknown'] is not False or layer['track_unknown_space'] is not True:
        raise ValueError('Recorded-route mode requires unknown-space checks')
    footprint = np.asarray(yaml.safe_load(layer['footprint']), dtype=float)
    padding = float(layer['footprint_padding'])
    if (footprint.ndim != 2 or footprint.shape[1] != 2 or len(footprint) < 3
            or not np.isfinite(footprint).all() or not 0. <= padding <= .12):
        raise ValueError('Invalid wheelchair footprint')
    bounds = np.array([footprint.min(axis=0) - padding, footprint.max(axis=0) + padding])
    origin = np.array(geometry[3:])
    radius = np.linalg.norm(np.maximum(abs(bounds[0]), abs(bounds[1])))
    margin = step.max() / 2. + radius * np.max(np.abs(np.diff(yaw))) / 2.
    swept = bounds + np.array([[-margin], [margin]])
    if not all(footprint_is_free(checked_grid, origin, resolution, point, heading, swept)
               for point, heading in zip(xy, yaw)):
        raise ValueError('Recorded path touches unknown or occupied space with the chair footprint')
    return {
        'recorded_poses': np.column_stack((xy, yaw)).ravel().tolist(),
        'recorded_grid_sha256': hashlib.sha256(occupancy.tobytes()).hexdigest(),
        'recorded_grid_geometry': geometry,
        'recorded_footprint_bounds': bounds.ravel().tolist(),
        **extra,
    }


def loop_parameters(directory):
    directory = Path(directory)
    profile = yaml.safe_load((directory / 'location.yaml').read_text())
    if not is_lingkar_teknik_manual_v2(directory, profile):
        raise ValueError('Putaran Teknik memerlukan peta Manual V2 yang terverifikasi')
    source = (directory / 'rute_keliling_nav2/rute_keliling_nav2.json').read_bytes()
    if hashlib.sha256(source).hexdigest() != '6547d61d69d4de4d5eb5c062858ae74cef7ae6c74c39f2121ad7b37e9b573383':
        raise ValueError('Berkas rute keliling berbeda dari rute yang telah diperiksa')
    route = json.loads(source)
    path = np.asarray(route['path_xy_yaw_rad'])
    # Finish just before the starting pose so a closed path cannot immediately
    # satisfy Nav2's goal checker at departure.
    end = np.flatnonzero(np.linalg.norm(path[:, :2] - path[0, :2], axis=1) >= 1.)[-1]
    goals = [[*point['xy_m'], math.radians(point['yaw_deg'])] for point in route['waypoints'][1:]]
    goals.append(path[end].tolist())
    return {'loop_path_poses': path[:end+1].ravel().tolist(),
            'loop_goal_poses': [value for pose in goals for value in pose]}


def sglc_controller_overlays(config_dir, route_name):
    config_dir = Path(config_dir)
    base = (config_dir / 'sglc_preview.yaml',)
    if route_name == 'dalam':
        return (*base, config_dir / 'sglc_dalam.yaml')
    return base


def sglc_drive_parameters(route_file, route_name, directory, config):
    """Load an audited forward SGLC route on the verified map."""
    if route_name not in ('tangga', 'dalam', 'putar'):
        raise ValueError('AUTO SGLC requires an audited route')
    directory = Path(directory)
    profile = yaml.safe_load((directory / 'location.yaml').read_text())
    if not is_lingkar_teknik_manual_v2(directory, profile):
        raise ValueError('Rute AUTO SGLC memerlukan peta Manual V2 Lingkar Teknik')
    source = Path(route_file).read_bytes()
    if hashlib.sha256(source).hexdigest() != SGLC_ROUTES_SHA256:
        raise ValueError('Rute AUTO SGLC berbeda dari hasil audit')
    spec = json.loads(source)
    for asset, key in (('map.pgm', 'map_pgm_sha256'), ('map.yaml', 'map_yaml_sha256')):
        if hashlib.sha256((directory / asset).read_bytes()).hexdigest() != spec[key]:
            raise ValueError(f'Rute SGLC berbeda dari aset Manual V2 {asset}')
    poses = np.asarray(spec['routes'][route_name]['poses'], dtype=float)
    if route_name == 'putar':
        # FollowPath would otherwise see the start of the closed path as its goal.
        distance_from_start = np.linalg.norm(poses[:, :2] - poses[0, :2], axis=1)
        end = np.flatnonzero(distance_from_start >= 1.)[-1]
        poses = poses[:end+1]
    occupancy, geometry, _ = recorded_occupancy(directory)
    layer = yaml.safe_load(Path(config).read_text())['global_costmap']['global_costmap']['ros__parameters']
    footprint = np.asarray(yaml.safe_load(layer['footprint']), dtype=float)
    padding = float(layer['footprint_padding'])
    bounds = np.array([footprint.min(axis=0) - padding, footprint.max(axis=0) + padding])
    origin = np.asarray(geometry[3:])
    radius = np.linalg.norm(np.max(np.abs(bounds), axis=0))
    for start, end in zip(poses, poses[1:]):
        step = end[:2] - start[:2]
        distance, yaw_change = np.linalg.norm(step), wrapped(end[2] - start[2])
        count = max(1, math.ceil(max(distance, abs(yaw_change)) / .04))
        margin = (distance + radius * abs(yaw_change)) / (2 * count)
        swept = bounds + np.array([[-margin], [margin]])
        for part in np.linspace(0., 1., count + 1):
            if not footprint_is_free(occupancy, origin, geometry[2], start[:2] + part * step,
                                     start[2] + part * yaw_change, swept):
                raise ValueError('Tapak rute SGLC menyentuh sel yang belum bebas di Manual V2')
    return {'recorded_poses': poses.ravel().tolist(),
            'recorded_grid_sha256': hashlib.sha256(occupancy.tobytes()).hexdigest(),
            'recorded_grid_geometry': geometry, 'recorded_footprint_bounds': bounds.ravel().tolist()}


def next_loop_goal(path, goals, current):
    """Find the next waypoint in the saved route's forward order."""
    x, y, yaw = current
    xy = np.array([x, y])
    distance = np.linalg.norm(path[:, :2] - xy, axis=1)
    heading_error = np.abs(wrapped(path[:, 2] - yaw))
    nearby = np.flatnonzero((distance <= 3.) & (heading_error <= math.pi / 3.))
    if not len(nearby):
        return None
    anchor = nearby[np.argmin(distance[nearby] + .5 * heading_error[nearby])]
    waypoint_indices = np.argmin(
        np.linalg.norm(goals[:, None, :2] - path[None, :, :2], axis=2), axis=1)
    forward = np.array([math.cos(yaw), math.sin(yaw)])
    ahead = (goals[:, :2] - xy) @ forward > 0.
    upcoming = np.flatnonzero((waypoint_indices > anchor) & ahead)
    return int(upcoming[0]) if len(upcoming) else None


def near_route(poses, xy, yaw, starting):
    """Require a matched start, then track the corridor and orientation."""
    if starting:
        return bool(np.linalg.norm(poses[0, :2] - xy) <= .18
                    and abs(wrapped(poses[0, 2] - yaw)) <= .22)
    distances = np.linalg.norm(poses[:, :2] - xy, axis=1)
    closest = int(distances.argmin())
    return bool(distances[closest] <= .22 and abs(wrapped(poses[closest, 2] - yaw)) <= .44)
