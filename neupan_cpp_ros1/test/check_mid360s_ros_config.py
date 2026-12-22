#!/usr/bin/env python3
"""Resolve simulation launch parameters against a sourced ROS1 workspace. No nodes started."""
from pathlib import Path
import sys

import roslaunch
import rospkg

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG/'scripts'))
import fw_mini_sim_sensor as mid
import rviz_sim  # Confirm the imported virtual world uses this profile.


def check(name, namespace, fastlio):
    args = ['fastlio:='+str(fastlio).lower(), 'use_rviz:=false']
    source = str(PKG/'launch'/(name+'.launch'))
    cfg = roslaunch.config.load_config_default([(source,args)],None,verbose=False,assign_machines=False)
    prefix = '/'+namespace+'/'
    params = {k[len(prefix):]:v.value for k,v in cfg.params.items() if k.startswith(prefix)}
    assert all(n.package not in ('livox_ros_driver2','yhs_can_control') for n in cfg.nodes)
    assert params['cloud_to_scan/target_frame']==namespace+'/base_link'
    for key in ('range_min','range_max'):
        assert params['cloud_to_scan/'+key]==params['planner/scan_'+key]==mid.SPEC[key]
    for key in ('min_height','max_height','angle_increment'):
        assert params['cloud_to_scan/'+key]==mid.sensor_config()[key]
    assert params['cloud_to_scan/scan_time']==mid.PERIOD
    assert any(n.type=='fastlio_mapping' for n in cfg.nodes)==fastlio
    assert any(n.type=='livox_local_filter_node' for n in cfg.nodes)==fastlio
    if fastlio:
        assert params['preprocess/blind']==params['lidar_filter/sensor_min_range']==mid.LIO['blind']
        assert params['mapping/det_range']==params['lidar_filter/max_range']==mid.LIO['det_range']
        assert params['common/lid_topic']==prefix+'livox/lidar_local'
        assert params['common/imu_topic']==prefix+'livox/imu'
        for key in ('filter_size_map','filter_size_surf','max_iteration','point_filter_num'):
            assert params[key]==mid.LIO[key],key
        for key in ('acc_cov','gyr_cov','b_acc_cov','b_gyr_cov','fov_degree','extrinsic_est_en',
                    'extrinsic_T','extrinsic_R'):
            assert params['mapping/'+key]==mid.LIO[key],key
    print(name,'fastlio='+str(fastlio),'OK')


if __name__=='__main__':
    assert Path(rospkg.RosPack().get_path('neupan_cpp_ros1')).resolve()==PKG
    assert rviz_sim.mid.PROFILE==mid.PROFILE
    for launch in ['sim_dynamic_avoidance','sim_dual_ackermann','sim_local_avoidance_demo','sim_complete']:
        ns='neupan_dynamic_sim' if launch=='sim_dynamic_avoidance' else 'neupan_sim'
        check(launch,ns,False)
        if launch!='sim_complete':  # The default omnidirectional chassis has no dual-Ackermann IMU model.
            check(launch,ns,True)
