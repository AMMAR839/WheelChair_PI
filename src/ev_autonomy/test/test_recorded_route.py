import hashlib
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from ev_autonomy import recorded_route
from ev_autonomy.recorded_route import load_route_parameters, next_loop_goal


@pytest.mark.parametrize('pose, expected', [
    ((.2, .1, 0.), 0),
    ((25., .4, 0.), 2),
    ((25., .4, np.pi), None),
    ((25., 4., 0.), None),
])
def test_loop_resume_uses_waypoints_ahead_in_saved_order(pose, expected):
    x = np.arange(41, dtype=float)
    path = np.column_stack((x, np.zeros_like(x), np.zeros_like(x)))
    goals = path[[10, 20, 30, 40]]
    assert next_loop_goal(path, goals, pose) == expected


def write_map(folder, pixels, *, preview):
    folder.mkdir(exist_ok=True)
    rows, cols = pixels.shape
    image = folder / 'map.pgm'
    image.write_bytes(f'P5\n{cols} {rows}\n255\n'.encode() + pixels[::-1].tobytes())
    (folder / 'map.yaml').write_text(yaml.safe_dump({
        'image': image.name, 'resolution': 0.2, 'origin': [0.0, 0.0, 0.0],
        'mode': 'trinary', 'negate': 0, 'free_thresh': 0.196, 'occupied_thresh': 0.65,
    }))
    (folder / 'location.yaml').write_text(yaml.safe_dump({
        'frame_id': 'map', 'saved_map_frame': 'saved_map',
        'map_from_saved_map_translation': [0.0, 0.0, 0.0],
        'source_sha256': 'same_source', 'gray_floor_preview': preview,
        'projection_floor_source': 'reprojected_scan_ground_and_separate_visits',
    }))
    return hashlib.sha256(image.read_bytes()).hexdigest()


def test_edited_map_requires_floor_support_at_every_route_pose(tmp_path):
    primary, reference = tmp_path / 'edited', tmp_path / 'scan'
    clear = np.full((40, 45), 254, dtype=np.uint8)
    write_map(primary, clear, preview=True)
    scan = clear.copy()
    scan[0, 0] = 205
    config = Path(__file__).resolve().parents[1] / 'config/navigation.yaml'
    route = tmp_path / 'route.json'
    spec = {'routes': [{
        'id': 1, 'nav2_status': 4, 'matches_recorded_track_0p5m': True,
        'ordered_deviation_m': 0.0, 'start_yaw_deg': 0.0, 'goal_yaw_deg': 0.0,
        'reference_xy_m': [[2.0 + i / 10, 4.0] for i in range(31)],
    }]}

    spec['map_sha256'] = write_map(reference, scan, preview=False)
    route.write_text(json.dumps(spec))
    with pytest.raises(ValueError, match='does not match'):
        load_route_parameters(route, 1, primary, config)
    checked = load_route_parameters(route, 1, primary, config, reference)
    assert checked['recorded_floor_map_directory'] == str(reference)
    assert checked['recorded_grid_sha256'] != checked['recorded_floor_grid_sha256']

    scan[20, 17] = 205
    spec['map_sha256'] = write_map(reference, scan, preview=False)
    route.write_text(json.dumps(spec))
    with pytest.raises(ValueError, match='touches unknown'):
        load_route_parameters(route, 1, primary, config, reference)


def test_manual_v2_uses_only_its_own_grid_for_legacy_route(tmp_path, monkeypatch):
    primary = tmp_path / 'manual_v2'
    scan = tmp_path / 'old_floor_map'
    pixels = np.full((40, 45), 254, dtype=np.uint8)
    write_map(primary, pixels, preview=True)
    config = Path(__file__).resolve().parents[1] / 'config/navigation.yaml'
    route = tmp_path / 'route.json'
    route.write_text(json.dumps({
        'map_sha256': 'previous_floor_grid',
        'routes': [{
            'id': 1, 'nav2_status': 4, 'matches_recorded_track_0p5m': True,
            'ordered_deviation_m': 0.0, 'start_yaw_deg': 0.0, 'goal_yaw_deg': 0.0,
            'reference_xy_m': [[2.0 + i / 10, 4.0] for i in range(31)],
        }],
    }))
    monkeypatch.setattr(recorded_route, 'is_lingkar_teknik_manual_v2', lambda *_: True)
    monkeypatch.setattr(recorded_route, 'LINGKAR_TEKNIK_SHORT_ROUTES_SHA256',
                        hashlib.sha256(route.read_bytes()).hexdigest())
    checked = load_route_parameters(route, 1, primary, config, scan)
    assert 'recorded_floor_map_directory' not in checked

    pixels[20, 17] = 0
    write_map(primary, pixels, preview=True)
    with pytest.raises(ValueError, match='touches unknown or occupied'):
        load_route_parameters(route, 1, primary, config, scan)


def test_sglc_loop_ends_away_from_its_departure_pose(tmp_path, monkeypatch):
    image_hash = write_map(tmp_path, np.full((60, 60), 254, dtype=np.uint8), preview=False)
    poses = [[4., 4., 0.], [6., 4., 0.], [7., 6., 1.],
             [4., 7., 3.], [4., 5.1, -1.57], [4., 4., -1.57]]
    route = tmp_path / 'sglc.json'
    route.write_text(json.dumps({
        'map_pgm_sha256': image_hash,
        'map_yaml_sha256': hashlib.sha256((tmp_path / 'map.yaml').read_bytes()).hexdigest(),
        'routes': {'putar': {'poses': poses}},
    }))
    monkeypatch.setattr(recorded_route, 'is_lingkar_teknik_manual_v2', lambda *_: True)
    monkeypatch.setattr(recorded_route, 'SGLC_ROUTES_SHA256',
                        hashlib.sha256(route.read_bytes()).hexdigest())
    config = Path(__file__).resolve().parents[1] / 'config/navigation.yaml'

    params = recorded_route.sglc_drive_parameters(route, 'putar', tmp_path, config)

    np.testing.assert_equal(np.asarray(params['recorded_poses']).reshape(-1, 3), poses[:-1])
