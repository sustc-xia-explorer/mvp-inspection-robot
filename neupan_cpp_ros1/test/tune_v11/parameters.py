#!/usr/bin/env python3
"""Document every semantic YAML change and its evidence. Fail on unmapped settings."""
import argparse
import json
from pathlib import Path
import yaml
from audit import export
from case_tables import md
from evidence import E, OUT, PKG

WHY={
'profile':('限定离线使用，保留原 F04 与实车默认文件','兼容性 32+9 条'),
'adjust.acceleration_change_weight':('对相邻线加速度之差加二次代价，首步以实际控制周期为准','静态 32，148–152'),
'adjust.adaptive_rho_ratio':('残差失衡时更早调整 OSQP 的 rho，保持 solver_eps','遮挡及折返，139–145'),
'adjust.check_jerk_horizon':('核对转向锥收紧时未来各控制拍能否回收加速度','遮挡 0.6、近穿，21、31'),
'adjust.control_change_weight':('减小角速度变化的软惩罚，让车辆在进弯前对齐','直角和连续转弯，34–53'),
'adjust.d_max':('缩小软净距的奖励区间，避免被远处的墙面持续推离中心线','走廊、随机 14891'),
'adjust.d_min':('保留物理足迹和独立近距保护，降低拥挤处软净距与前进之间的冲突','四条停滞，02–11'),
'adjust.encounter_weight':('为每个预测时刻增加可松弛的行驶弧长预算，转向也消耗预算','近距横穿与折返，172–179'),
'dual_ackermann.heading_enter':('较早识别不易连续前进的朝向，允许先对齐再滚动','掉头、后方目标和保护，03–11'),
'dual_ackermann.lookahead':('缩短车体追踪的目标点前视，减少切弯和错误切换路线段','带墙直角与随机场景，06–11、34–53'),
'dual_ackermann.reference_linear_jerk':('按剩余速度差逐渐收回加速度，轮组未动时抑制参考加速度累积','短锐角、原地转向后起步，137–138、158–171、227–232'),
'dual_ackermann.reference_forward_acceleration':('只限制正向参考速度的增长率，保留负向减速和原有物理约束','静态与横穿，209–218'),
'dynamic_avoidance.acceleration_preview':('用连续圆弧位移变化建立速度增长的附加假设','加速横穿，61、单元测试'),
'dynamic_avoidance.coast_duration':('仅为已确认的运动圆弧保留短时预测，丢点时保持同一目标的让行决定，超时释放','遮挡、整帧无回波，70、233–234、240–242'),
'dynamic_avoidance.crossing_entry_preview':('仅延长横向切入的加速预测，退出按实测速度判断','折返、遮挡与横穿'),
'dynamic_avoidance.crossing_commit_time':('以车速换算纵向余量，已近并行、此前未让行且没有横向重叠时避免临时改到人后方','错时横穿与遮挡，173–181、196、235–244'),
'dynamic_avoidance.encounter_margin':('保留从车头到已拟合动态表面之间的纵向软余量','停后启动、临时占道'),
'dynamic_avoidance.min_motion_points':('对移动判断要求至少六个有效点，稀疏点仍进入测量障碍集合','静态墙角、稀疏点单测，33、214'),
'dynamic_avoidance.open_pass_after':('两侧均实测有足够转向空间且目标已停稳时，允许生成侧向参考','停止堵路与重新起步，54–55'),
'dynamic_avoidance.passage_bias':('按可用侧隙在一段纵向距离内逐步形成侧向参考，单位 m','停止堵路、对向侧让'),
'dynamic_avoidance.pause_memory':('受限区域内暂时静止仍保留占用记忆，避免折返时过早抢行','折返、停留和门洞'),
'dynamic_avoidance.turn_reserve':('等待前保留重新绕行所需的转向空间，开阔处避免重复扣减迎面接近距离','持续堵路与远距对向，25–30、220–226'),
'ipath.arrive_threshold':('收紧规划器自身的到达半径，减少终点误差及末段突停','静态 32，162–165')
}

def flatten(d,prefix=''):
    for k,v in d.items():
        if isinstance(v,dict):
            yield from flatten(v,prefix+k+'.')
        else:
            yield prefix+k,v

def display(value):
    if value is None:return '未配置'
    if isinstance(value,str):return value
    return json.dumps(value,ensure_ascii=False)

def generate(out,profile):
    read=lambda p:dict(flatten(yaml.safe_load(p.read_text())))
    a,b=read(E/'before/fw_mini_speed_v11_ipc_sim.yaml'),read(profile)
    changes=[]
    assert not set(a)-set(b)
    for key in sorted(b):
        if a.get(key)==b[key]:continue
        reason,related=WHY[key]
        changes.append(dict(parameter=key,old=display(a.get(key)),new=display(b[key]),why=reason,evidence=related))
    export(out/'parameters.csv',changes)
    report='# F04 与室内仿真配置对照\n\n[返回总览](index.html) · [各组结果](results.md) · [按轮次列出的参数](trial_parameters.csv) · [各批筛选记录](trial_batches.csv)\n\n'
    report+='旧列的“未配置”表示原 YAML 没有该键。新增实验功能由独立配置开启。表中轮次用于定位对照试验，相互关联的改动以最终闭环回归为准。\n\n'
    report+=md('全部不同项',['参数','原 F04','室内仿真','依据','验证组或轮次'],[list(r.values()) for r in changes])
    retained='ref_speed receding step_time control_period robot.max_speed robot.max_acce robot.length robot.width dual_ackermann.axle_distance dual_ackermann.track_width dual_ackermann.linear_jerk dual_ackermann.angular_jerk dual_ackermann.command_linear_jerk dual_ackermann.command_angular_jerk dual_ackermann.braking_acceleration dual_ackermann.steering_limit dual_ackermann.rolling_steering_limit dual_ackermann.steering_rate dual_ackermann.wheel_speed_limit collision_threshold pan.iter_num pan.dune_max_num pan.nrmp_max_num pan.flow_time_band pan.compensate_scan_age adjust.solver_eps local_avoidance.clearance_margin local_avoidance.replan_margin dynamic_avoidance.nrmp_primary dynamic_avoidance.nrmp_static_recovery dynamic_avoidance.velocity_window'.split()
    assert all(a[key]==b[key] for key in retained)
    report+=md('未改的主要设置',['参数','两版共同值'],[[k,display(a[k])] for k in retained])
    report+='长度与距离以米计，时间以秒计，角度以弧度计。车身外形、轮距、轴距、转向角和车轮速度上限均需在改变平台后重新标定并复测。\n'
    (out/'parameters.md').write_text(report)
    print('Changed',len(changes),'preserved checks',len(retained))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=OUT)
    p.add_argument('--profile',type=Path,default=PKG/'test/data/fw_mini_speed_v11_f04_indoor_sim.yaml')
    a=p.parse_args()
    generate(a.out,a.profile)
