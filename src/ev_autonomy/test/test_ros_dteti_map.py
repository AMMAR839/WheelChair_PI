"""Load the installed Nav2 map server and reference viewer, with no motor nodes."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import pytest
import yaml

pytest.importorskip('rclpy')
import rclpy
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as PosePath
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


def test_dteti_assets_load_in_nav2_and_goal_stays_a_preview(tmp_path, monkeypatch):
    try:
        share=Path(get_package_share_directory('ev_autonomy'))
    except PackageNotFoundError:
        pytest.skip('Build ev_autonomy and source install/setup.bash first')
    folder=share/'maps/dteti'
    profile=yaml.safe_load((folder/'location.yaml').read_text())
    monkeypatch.setenv('ROS_DOMAIN_ID','219')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    log_path=tmp_path/'dteti_launch.log'
    log=log_path.open('w')
    process=subprocess.Popen(['ros2','launch','ev_autonomy','dteti_map.launch.py',
        'rviz:=false','with_joystick:=false'], stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True)
    rclpy.init()
    node=rclpy.create_node('dteti_integration_check')
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
    seen={}
    for cls,name,key in [(OccupancyGrid,'/map','grid'),
            (PointCloud2,'/dteti/map_points','cloud'),
            (PosePath,'/dteti/reference_trajectory','path'),
            (PoseStamped,'/dteti/selected_goal','goal')]:
        node.create_subscription(cls,name,lambda msg,k=key:seen.update({k:msg}),qos)
    goal_pub=node.create_publisher(PoseStamped,'/goal_pose',1)
    def wait(condition,timeout=15):
        deadline=time.monotonic()+timeout
        while not condition() and time.monotonic()<deadline:
            assert process.poll() is None, log_path.read_text()
            rclpy.spin_once(node,timeout_sec=.05)
        assert condition(), log_path.read_text()
    try:
        wait(lambda: {'grid','cloud','path'} <= seen.keys())
        grid=seen['grid']; stats=profile['projection_statistics']
        values=np.array(grid.data)
        assert grid.header.frame_id=='map'
        assert (grid.info.width,grid.info.height)==(stats['width'],stats['height'])
        assert int((values==-1).sum())==stats['unknown_cells']
        assert int((values==0).sum())==stats['free_cells']
        assert int((values==100).sum())==stats['occupied_cells']
        assert seen['cloud'].width==10856 and len(seen['path'].poses)==1652
        assert seen['cloud'].header.frame_id==profile['saved_map_frame']
        wait(lambda:node.count_subscribers('/goal_pose')>0)
        unknown=int(np.flatnonzero(values==-1)[0])
        invalid=PoseStamped();invalid.header.frame_id='map';invalid.pose.orientation.w=1.
        invalid.pose.position.x=grid.info.origin.position.x+(unknown%grid.info.width+.5)*grid.info.resolution
        invalid.pose.position.y=grid.info.origin.position.y+(unknown//grid.info.width+.5)*grid.info.resolution
        goal_pub.publish(invalid)
        deadline=time.monotonic()+.3
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.02)
        assert 'goal' not in seen
        index=int(np.flatnonzero(values==0)[0])
        goal=PoseStamped();goal.header.frame_id='map'
        goal.header.stamp=node.get_clock().now().to_msg();goal.pose.orientation.w=1.
        goal.pose.position.x=grid.info.origin.position.x+(index%grid.info.width+.5)*grid.info.resolution
        goal.pose.position.y=grid.info.origin.position.y+(index//grid.info.width+.5)*grid.info.resolution
        wait(lambda:node.count_subscribers('/goal_pose')>0)
        goal_pub.publish(goal)
        wait(lambda:'goal' in seen)
        assert seen['goal'].pose.position.x==goal.pose.position.x
        assert not node.count_publishers('/cmd_vel_selected')
        assert not node.count_publishers('/cmd_vel')
        report={'map_server':'active','pcd_points':seen['cloud'].width,
                'reference_poses':len(seen['path'].poses),'occupancy_counts_verified':True,
                'goal_selection_verified':True,'unknown_goal_rejected':True,'motion_started':False,
                'navigation_ready':profile['navigation_ready']}
        evidence=Path(__file__).resolve().parents[3]/'firmware/diagnosis_logs/dteti_integration_20261117'
        evidence.mkdir(exist_ok=True,parents=True)
        (evidence/'runtime_verified.json').write_text(json.dumps(report,indent=2)+'\n')
    finally:
        node.destroy_node();rclpy.shutdown()
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
        log.close()
        evidence=Path(__file__).resolve().parents[3]/'firmware/diagnosis_logs/dteti_integration_20261117'
        if evidence.is_dir():
            (evidence/'runtime.log').write_text(log_path.read_text())
