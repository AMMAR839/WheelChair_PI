from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
import yaml

from ev_autonomy.map_assets import Projection, prepare, project, read_pcd, read_occupancy


def pcd(path, rows, fields='x y z'):
    names=fields.split()
    path.write_text('VERSION 0.7\nFIELDS '+fields+'\nCOUNT '+' '.join(['1']*len(names))+
                   '\nPOINTS '+str(len(rows))+'\nDATA ascii\n'+
                   '\n'.join(' '.join(map(str,row)) for row in rows)+'\n')


def test_reader_uses_named_xyz_columns_and_rejects_incorrect_count(tmp_path):
    path=tmp_path/'test.pcd'; pcd(path, [[99,1,2,3]], 'intensity z x y')
    assert np.array_equal(read_pcd(path), [[2,3,1]])
    path.write_text(path.read_text().replace('POINTS 1','POINTS 2'))
    with pytest.raises(ValueError, match='dimensions'):
        read_pcd(path)


def test_compressed_and_nonfinite_pcd_are_rejected(tmp_path):
    path=tmp_path/'test.pcd'; path.write_text('DATA binary_compressed\n')
    with pytest.raises(ValueError, match='ASCII'):
        read_pcd(path)
    pcd(path, [[0,0,float('nan')]])
    with pytest.raises(ValueError, match='nonfinite'):
        read_pcd(path)


def test_free_requires_floor_evidence_obstacle_wins_unknown_stays_unknown():
    points=[[0,0,0], [1,0,0], [1,0,.5], [0,1,3], [1,1,-.5]]
    config=Projection(resolution=1., floor_z=0., padding=0.)
    grid,stats=project(points, config)
    assert grid.tolist() == [[254,0],[205,0]]
    assert stats['free_cells']==1 and stats['occupied_cells']==2 and stats['unknown_cells']==1
    assert stats['origin'] == [0.,0.,0.]


def test_negative_coordinates_use_floor_and_grid_allocation_is_bounded():
    config=Projection(resolution=1., floor_z=0., padding=0.)
    grid,stats=project([[-.1,-.1,0], [1.,1.,0]], config)
    assert stats['origin']==[-1.,-1.,0.]
    assert grid.shape==(3,3) and grid[0,0]==254 and grid[2,2]==254
    with pytest.raises(ValueError, match='max_cells'):
        project([[-.1,-.1,0], [10.,10.,0]], replace(config, max_cells=5))


@pytest.mark.parametrize('changes', [{'resolution':0.}, {'floor_z':float('nan')},
    {'floor_tolerance':.2}, {'padding':-1.}, {'max_cells':0}])
def test_invalid_projection_rejected(changes):
    with pytest.raises(ValueError):
        replace(Projection(), **changes)


def test_export_preserves_world_axes_original_and_unknown_nav2_threshold(tmp_path):
    source=tmp_path/'source.pcd'; pcd(source, [[0,0,0],[1,1,.5],[1,0,3]])
    before=source.read_bytes()
    trajectory=tmp_path/'poses.txt'; trajectory.write_text('1 0 0 1 0 0 0 1\n2 1 1 1 0 0 0 1\n')
    out=tmp_path/'out'
    result=prepare(source,trajectory,out,Projection(resolution=1.,floor_z=0.,padding=0.))
    assert source.read_bytes()==before and (out/'map.pcd').read_bytes()==before
    assert not result['navigation_ready'] and not result['floor_height_measured']
    raw=(out/'map.pgm').read_bytes().split(b'\n',3)[3]
    # PGM row zero is high Y; ROS grid row zero is low Y.
    assert list(raw)==[205,0,254,205]
    grid,_ = read_occupancy(out)
    assert grid.tolist()==[[254,205],[205,0]]
    meta=yaml.safe_load((out/'map.yaml').read_text())
    occupancy=(255-205)/255
    assert meta['free_thresh'] < occupancy < meta['occupied_thresh']
    with pytest.raises(FileExistsError):
        prepare(source,trajectory,out,Projection(floor_z=0.))


def test_invalid_trajectory_does_not_create_destination(tmp_path):
    source=tmp_path/'source.pcd';pcd(source,[[0,0,0]])
    path=tmp_path/'poses.txt';path.write_text('2 0 0 0 0 0 0 1\n1 0 0 0 0 0 0 1\n')
    with pytest.raises(ValueError,match='monotonic'):
        prepare(source,path,tmp_path/'out',Projection(floor_z=0.))
    assert not (tmp_path/'out').exists()
