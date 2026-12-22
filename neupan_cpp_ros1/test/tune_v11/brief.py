#!/usr/bin/env python3
"""Generate the offline, printable Chinese review from measured CSVs and trajectories."""
import argparse
from html import escape
import json
import math
from pathlib import Path

from case_tables import casepage, cm
from evidence import E, OUT, load, table, static_map

NAVY, OLD, NEW, OK = '#142d47', '#bf5913', '#075fca', '#007461'
GRID, OBSTACLE, GRAY = '#dbe6ee', '#c3cfdb', '#50667e'
NAMES = dict(local='本机', ipc='工控机')
STALL = dict(bar_auto_180='绕杆掉头', random_14891='随机障碍',
             corridor_forward='走廊去程', corridor_return='走廊返程')


def article(title, lead, content, group, section, count=6):
    return f"""<article><header><b>NeuPAN C++　/　V11 F04</b><span>{group}　·　离线仿真</span></header>
    <div><h1>{title}</h1><p class="lead">{lead}</p></div>
    {content}<footer><small>室内高速导航　·　实验配置 245　·　2026.12.22</small>
    <a href="index.html">交互回放与逐场记录 ↗</a><b>{section:02d}　/　{count:02d}</b></footer></article>"""


def metrics(*rows):
    parts = ['<div class="statlist">']
    for key, val, text in rows:
        warn = ' class="warn"' if val.startswith('!') else ''
        parts.append(f'<div><small>{key}</small><strong{warn}>{val.lstrip("!")}</strong><span>{text}</span></div>')
    return ''.join(parts)+'</div>'


def legend(*values):
    return '<div class="legend">'+''.join(
        f'<span style="--key:{color}">{name}</span>' for color, name in values)+'</div>'


def plot(w, h, contents, desc):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" role="img" '
            f'aria-label="{escape(desc)}">'+''.join(contents)+'</svg>')


def line(x, y, xx, yy, color, weight=1, dash=''):
    return (f'<path d="M{x:.1f} {y:.1f}L{xx:.1f} {yy:.1f}" stroke="{color}" '
            f'stroke-width="{weight}" stroke-dasharray="{dash or "none"}"/>')


def text(x, y, label, color=GRAY, align='start', size=13):
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{align}" '
            f'fill="{color}">{escape(str(label))}</text>')


def dot(x, y, r, fill, stroke='white', weight=1.5):
    return (f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r:.2f}" fill="{fill}" '
            f'stroke="{stroke}" stroke-width="{weight}"/>')


def pts(points, stroke, weight=2.5, dash='', fill='none', close=False):
    data = ' '.join(f'{x:.2f},{y:.2f}' for x, y in points)
    return (f'<{"polygon" if close else "polyline"} points="{data}" stroke="{stroke}" '
            f'stroke-width="{weight}" fill="{fill}" stroke-linecap="round" '
            f'stroke-linejoin="round" stroke-dasharray="{dash or "none"}"/>')


def tab(head, rows):
    tr = lambda cells, tag: '<tr>'+''.join(f'<{tag}>{v}</{tag}>' for v in cells)+'</tr>'
    return '<table><thead>'+tr(head,'th')+'</thead><tbody>'+''.join(
        tr(values,'td') for values in rows)+'</tbody></table>'


def xy(rows):
    return [(float(r['x']),float(r['y'])) for r in rows]


def map_plot(scene, trace, height, title, old=None, tick=None):
    w, h = 472, height
    path = scene['path']
    here = xy(trace)
    stationary = list(scene['static'])
    dynamic, footprint = [], []
    if tick is not None:
        # Use the actor positions that were present at this exact recorded tick.
        items = [json.loads(r['actors']) for r in trace]
        for j, obj in enumerate(scene['actors']):
            series = [tuple(frame[j]) for frame in items]
            if len(set(series)) == 1:
                stationary.append((*series[tick],obj['radius']))
            else:
                dynamic.append((series,obj['radius']))
        x, y = here[tick]
        theta = float(trace[tick]['yaw'])
        c, s = math.cos(theta),math.sin(theta)
        a, b = [v*.5 for v in scene['body']]
        footprint = [(x+c*u-s*v, y+s*u+c*v) for u, v in [(-a,-b),(a,-b),(a,b),(-a,b)]]
    px,py = zip(*(here+path))
    cx,cy = (min(px)+max(px))*.5,(min(py)+max(py))*.5
    dx,dy = max(px)-min(px),max(py)-min(py)
    if tick is not None:
        cy=0
        dy=max(dy,1.98)
    scale = min((w-12)/(dx+.95),(h-10)/(dy+1.0))
    def p(u,v):
        return w*.5+scale*(u-cx),h*.5+scale*(cy-v)
    def assign(seq):
        return [p(*pair) for pair in seq]
    svg = ['<rect width="100%" height="100%" fill="#f4f8fb" rx="6"/>']
    for i in range(-7,8):
        x,y=p(i,i)
        if 0<x<w:svg.append(line(x,0,x,h,GRID,.65))
        if 0<y<h:svg.append(line(0,y,w,y,GRID,.65))
    for rect in scene.get('rects',[]):
        svg.append(pts(assign(rect),'#a6b4c3',.7,fill=OBSTACLE,close=True))
    if tick is not None:
        for a,b,c,d in scene['walls']:
            svg.append(line(*p(a,b),*p(c,d),OBSTACLE,2))
    for a,b,r in stationary:
        svg.append(dot(*p(a,b),r*scale,'#8196aa','#657e95',.8))
    svg.append(pts(assign(path),GRAY,1.9,'5 4'))
    svg.append(pts(assign(here),NEW,2.8))
    if old is not None:
        svg.append(pts(assign(old),OLD,2.6,'5 2'))
        svg.append(dot(*p(*old[-1]),4.4,OLD))
    else:
        for series,r in dynamic:
            svg.append(pts(assign(series),OLD,2,'3 3'))
            svg.append(dot(*p(*series[tick]),scale*r,OLD))
        svg.append(pts(assign(footprint),'white',1.2,fill=NEW,close=True))
        x,y=here[tick]
        svg.append(line(*p(x-.12*c,y-.12*s),*p(x+.135*c,y+.135*s),'white',2))
    svg.extend([dot(*p(*path[0]),3.3,'white',NAVY,2),dot(*p(*path[-1]),4.6,'white',OK,2.2),
                dot(*p(*path[-1]),1.7,OK,OK,.4)])
    return plot(w,h,svg,title)


def intro(old, now):
    base, curr = old['suites'],now['suites']
    st, dy = curr['static'],curr['matched']
    def meter(label, a, b, top, fmt):
        def bar(v,cls):
            return f'<div class="track {cls}"><i style="width:{100*v/top:.3f}%"></i></div>'
        return (f'<div class="meter"><div class="title"><span>{label}</span>'
                f'<b><span class="old">{fmt(a)}</span>　→　<span class="new">{fmt(b)}</span></b></div>'
                +bar(a,'old')+bar(b,'')+'</div>')
    changes = (meter('导航到达',base['static']['arrived'],st['arrived'],30,lambda v:f'{v}/30')
               +meter('偏差超过 10 cm',base['static']['over10'],st['over10'],30,lambda v:f'{v} 条')
               +meter('动态严格通过',base['matched']['strict'],dy['strict'],147,lambda v:f'{v}/147')
               +meter('动态碰撞',base['matched']['collision'],dy['collision'],147,lambda v:f'{v} 条'))
    blocks = metrics(('静态导航',f"{st['arrived']} / 30",'另有 2 条保护保持'),
                     ('高速相遇',f"{dy['strict']} / 147",'理想执行器 · 严格通过'),
                     ('高速相遇 · 有限执行器',f"{curr['lag']['strict']} / 147",'另有一拍指令排队'),
                     ('静态全项严格通过',f"!{st['strict']} / 32",'30 条导航 jerk 仍超限'))
    content=blocks+f"""
    <div class="twocol">
     <section class="box"><h2>同输入回归</h2>
       {legend((OLD,'原 F04'),(NEW,'实验配置 245'))}
       {changes}
     </section>
     <section class="box"><h2>哪些地方有变化</h2>
       <p class="caption">参考速度 0.74 m/s，最高 0.82 m/s。每 100 ms 更新，向前预测 15 步，每步 0.15 s。</p>
       {tab(['静态导航 · 本机','原 F04','实验配置'],[
           ('前进卡死',base['static']['stall_count'],st['stall_count']),
           ('最大有效偏差',cm(base['static']['max_effective_m'])+' cm',cm(st['max_effective_m'])+' cm'),
           ('各条平均最大偏差',cm(base['static']['mean_effective_m'])+' cm',cm(st['mean_effective_m'])+' cm'),
           ('平均平面 jerk RMS',f"{base['static']['mean_jerk']:.3f}",f"{st['mean_jerk']:.3f}")])}
       <p class="caption">两个版本使用同一组场景和相遇时钟。原 F04 有四条停滞后提前终止，统计保留其完整记录。</p>
     </section>
    </div>
    <div class="note">判读重点　静态到达和路径精度恢复，高速动态两套执行器均无碰撞。平面 jerk 的原限值为 0.22 m/s³，沿用原脚本，全套严格验收仍有未通过项。</div>"""
    return article('高速动态避障通过主测，静态平滑性仍需改善',
        '以本机原 F04 为对照，先核对能否到达，再复查净距、速度、航向和规划周期。',content,'本机同输入对照',1)


def stalls(base, local, records):
    maps=[]
    for name, desc in STALL.items():
        r=records['static',name]
        plot_svg=map_plot(static_map(local/'static',name),table(local/'static'/(name+'.csv')),133,
                          desc,old=xy(table(base/'static'/(name+'.csv'))))
        maps.append(f"""<figure class="map box"><div class="title"><h2>{desc}</h2>
            <a href="{casepage(r)}" class="tag">{name} ↗</a></div>{plot_svg}
            <figcaption>到达 {float(r['duration_s']):.1f} s　·　最小净距 {cm(r['min_gap_m'])} cm　·　偏差 {cm(r['effective_error_m'])} cm</figcaption></figure>""")
    content=(legend((OLD,'原 F04 与停滞点'),(NEW,'实验轨迹'),(GRAY,'参考路径'),(OK,'目标'))
        +'<div class="maps">'+''.join(maps)+'</div>'+
        '<div class="note">四条都曾连续 6.1 s 有有效求解却无法起步。第一步参考为 0.1125 m/s，净距软目标和转向限制同时生效。缩短前视并调整软净距后，车辆可先对齐或直接沿路线前进。</div>')
    return article('走到旧卡点后，小车能继续前进',
        '实线来自虚拟底盘反馈。每个网格为 1 m，各图等比例显示路线附近，点击场景名查看逐帧对照。',content,'本机 · 四条停滞',2)



def encounters(root, device, records, measured, passage_rows):
    charts=[]
    tests=[('V5_pass_gap1500_s07','1.50 m 净宽 · 行人主动侧让'),
           ('C_mixed_cross_gap800_v040_s07','0.80 m 净宽 · 横穿 0.4 m/s')]
    for name, desc in tests:
        r=records['lag',name]
        passage=next(x for x in passage_rows if x['suite']=='lag' and x['name']==name and x['device']==device)
        folder=root/'lag'/name
        trace=table(folder/'trace.csv')
        tick=round(float(passage['centre_time_s'])*10)
        t=float(trace[tick]['t'])
        pic=map_plot(load(folder/'scene.json'),trace,215,desc,tick=tick)
        charts.append(f"""<figure class="box"><div class="title"><h2>{desc}</h2>
         <a href="{casepage(r,t=t)}">{t:.1f} s ↗</a></div>{pic}
         <figcaption>此刻车速 {float(trace[tick]['v']):.2f} m/s　·　全程最小净距 {cm(r['min_gap_m'])} cm</figcaption>
         </figure>""")
    events=measured['suites']['lag']
    selected=['opposing','crossing','mixed_cross','v5_pass_yield','triple_stay']
    labels=['对向','单一横穿','混合横穿','主动侧让','混合停留']
    values=[]
    for kind,title in zip(selected,labels):
        items=[r for (s,n),r in records.items() if s=='lag' and r['kind']==kind]
        values.append((title,len(items),sum(int(r['stop_count'])>0 for r in items),
             f"{max(float(r['longest_stop_s']) for r in items):.1f}",
             cm(min(float(r['min_gap_m']) for r in items))))
    content=(legend((NEW,'小车与行驶轨迹'),(OLD,'行人与移动轨迹'),(GRAY,'固定障碍与参考线'))+
        '<div class="twocol">'+''.join(charts)+'</div>'+
        '<div class="twocol"><section class="box">'+tab(
            ['场景','条数','曾停','最长停 s','净距 cm'],values)+'</section>'+
        f"""<section class="box"><h2>如何安排相遇</h2>
          <p class="caption">按 0.74 m/s 巡航重排出发时钟。9 条主动侧让将来人上限从 0.4 调至 0.8 m/s。规划器只接收观测、路线与自身反馈。</p>
          <p class="caption">147 条含静态对照，其中 {events['moving']} 条有障碍物实际运动，{events['occupied']} 条占用前方通道。左表单列五类，停车按起步后、距终点 20 cm 外的实速低于 0.01 m/s 统计。</p></section></div>""")
    return article('小车能与侧让的行人同时经过开口',
        '两图截取车身中心过口附近的控制拍。左图两者同时在开口内，右图横穿点位于开口之后。',content,
        NAMES[device]+' · 有限执行器',3)


def recovery_curve(trace, event):
    t0=float(event['clear_s'])
    dt=float(event['recovery_s'])
    w,h=460,226
    x=lambda t:44+(t+1.5)*392/4
    svg=[]
    for v in [-1,0,1,2]:
        svg.append(line(x(v),21,x(v),201,GRID))
        svg.append(text(x(v),220,('+' if v>0 else '')+str(v)+' s',GRAY,'middle',12))
    for key,label,ceil,tolerance,color,y0 in [('v','车速 m/s',.8,.05,NEW,96),('yaw','航向误差绝对值 °',40,10,OLD,197)]:
        pts0=[(float(r['t'])-t0,abs(float(r[key]))*(180/math.pi if key=='yaw' else 1.0))
              for r in trace if -1.500001<=float(r['t'])-t0<=2.500001]
        assert max(v for t,v in pts0)<=ceil
        scale=lambda v:y0-v/ceil*66
        svg.append(text(5,y0-78,label,color,size=13))
        for v in (0,ceil):
            svg.append(line(x(-1.5),scale(v),x(2.5),scale(v),GRID))
            svg.append(text(37,scale(v)+4,v,GRAY,'end',12))
        svg.append(line(x(-1.5),scale(tolerance),x(2.5),scale(tolerance),GRAY,1,'4 4'))
        svg.append(pts([(x(t),scale(v)) for t,v in pts0],color))
        for t in [0,dt]:
            v=min(pts0,key=lambda z:abs(z[0]-t))[1]
            svg.append(dot(x(t),scale(v),3.9,OK if t else NAVY))
    for t,c,v in [(0,NAVY,'清空'),(dt,OK,'达标')]:
        svg.append(line(x(t),21,x(t),201,c,1.3,'2 3'))
        svg.append(text(x(t),16,v,c,'middle'))
    return plot(w,h,svg,'清空前后实速与绝对航向误差，时间以清空拍为 0')


def recoveries(root, device, records, measured, events):
    parts=[]
    for n,title in [('B_occlusion_v200_s19','遮挡慢穿 · 清空时仍在停车'),
                    ('V5_stop_gap1500_s07','停后侧让 · 清空时已在走')]:
        r=records['lag',n]
        ev=next(x for x in events if x['name']==n and x['suite']=='lag')
        trace=table(root/'lag'/n/'trace.csv')
        graph=recovery_curve(trace,ev)
        parts.append(f"""<figure class="box chart"><div class="title"><h2>{title}</h2>
        <a href="{casepage(r,t=round(float(ev['clear_s'])-1.5,1))}">{ev['recovery_s']} s ↗</a></div>
        <p class="caption">清空 {ev['clear_s']} s　·　实速 {float(ev['v_at_clear']):.3f} m/s　·　误差 {abs(float(ev['yaw_deg_at_clear'])):.2f}°</p>
        {graph}<figcaption>{n}</figcaption></figure>""")
    lag=measured['suites']['lag']
    zero=sum(float(x['recovery_s'])==0 for x in events if x['suite']=='lag')
    content=metrics(('已恢复 / 清空',f"{lag['events']-lag['not_recovered']} / {lag['events']}",'同一条路线可有多次清空'),
                    ('清空当拍达标',str(zero),f"全体 P90 为 {lag['p90_recovery_s']:.1f} s"),
                    ('清空时仍停',str(lag['stopped_at_clear']),f"这组最慢 {lag['still_max_s']:.1f} s"),
                    ('全体最慢',f"{lag['max_recovery_s']:.1f} s",'含低速行驶中回正'))+(
        '<div class="twocol">'+''.join(parts)+'</div>'+
        '<div class="note">横轴以通道清空为零点，水平虚线为两个判定阈值。左图需等待轮组对齐并起步，右图清空时已有速度，仍需回正。单看停车时间会遗漏后一类恢复。</div>')
    return article('最慢恢复的 1.7 秒里，小车已经在行驶',
        '从前方占用结束，计到首次同时满足实速 ≥ 0.05 m/s、航向误差 ≤ 10°。图中两段取自有限执行器组。',content,
        NAMES[device]+' · 清空到恢复',4)



def timing(device, measured):
    g=measured['suites']['matched']
    pace=measured['paced']
    values=[(title,*[f"{g[k+'_'+s+'_ms']:.2f}" for s in ('mean','p99','max')]) for title,k in
            [('点流','flow'),('DUNE','dune'),('NRMP','nrmp'),('其中 OSQP','osqp'),('规划整帧','frame')]]
    total=sum(x['intervals'] for x in pace)
    hz=total/sum(x['intervals']/x['observed_hz'] for x in pace)
    timing_rows=[]
    for label, entry in zip(('折返 0.8 m/s','混合横穿 0.8 m 净宽','停后侧让 1.5 m'),pace):
        assert label[0]==dict(B='折',C='混',V='停')[entry['case'][0]]
        timing_rows.append((label,entry['intervals'],f"{entry['observed_hz']:.4f}",f"{entry['p99_interval_ms']:.2f}",
                            f"{entry['p99_work_ms']:.2f}",f"{entry['max_work_ms']:.2f}",entry['missed_deadlines']))
    hist=[]
    for heading,key in [('平均','mean'),('P99','p99'),('最大','max')]:
        val=g['frame_'+key+'_ms']
        hist.append(f"""<div class="meter"><div class="title"><b>{heading}</b><span>{val:.2f} ms</span></div>
            <div class="track"><i style="width:{min(100,val)}%"></i></div></div>""")
    content=(metrics(('实钟平均频率',f'{hz:.3f} Hz','每 100 ms 开始一轮'),
                     ('实钟间隔',str(total),'三条串行控制记录'),
                     ('最长整轮工作',f"{max(x['max_work_ms'] for x in pace):.2f} ms",'含仿真和进程通信'),
                     ('错过截止时间',str(sum(x['missed_deadlines'] for x in pace)),'按调度时限统计'))+
        '<div class="twocol"><section class="box"><h2>高速相遇 147 条 · 核心用时 ms</h2>'+
        tab(['阶段','平均','P99','最大'],values)+'</section><section class="box"><h2>整帧占 100 ms 预算的比例</h2>'+
        ''.join(hist)+'<p class="caption">每帧按 PAN 实际迭代次数累计。OSQP 已计入 NRMP，整帧还含参考轨迹和保护逻辑。</p></section></div>'+
        '<section class="box"><h2>100 ms 实钟调度 · 时间列单位为 ms</h2>'+
        tab(['场景','间隔数','频率 Hz','间隔 P99','工作 P99','工作最大','超期'],timing_rows)+'</section>'+
        '<p class="caption">实钟测量覆盖仿真器、离线后端和进程间通信。未接入 ROS、实车传感器和底盘，不能据此确定实车调度上限。</p>')
    return article('把规划计算和整轮调度分开测量',
        '上方为三条实钟测试，中央为 147 条主测逐帧计时。控制周期 0.10 s，优化器预测步长为 0.15 s。',
        content,NAMES[device]+' · 周期与算力',5)


def scatter(old, new, key, threshold, scale, top, title):
    a=sorted([r for (k,n),r in old.items() if k=='static' and r['hold']=='False'],
             key=lambda r:float(r[key]))
    w,h=455,226
    x=lambda i:43+i*13.55
    y=lambda v:186-v*163/top
    svg=[]
    for i in range(5):
        v=top*i/4
        svg += [line(x(0)-6,y(v),x(29)+7,y(v),GRID),text(30,y(v)+4,f'{v:g}',GRAY,'end',12)]
    svg.extend([line(36,y(threshold),445,y(threshold),OK,1.5,'4 4'),
                text(447,13,'限值 '+str(threshold),OK,'end')])
    for i,r in enumerate(a):
        u=float(r[key])*scale
        v=float(new['static',r['name']][key])*scale
        assert max(u,v)<=top
        svg.append(line(x(i),y(u),x(i),y(v),'#96abbf',1.5))
        svg.append(dot(x(i),y(u),3.5,OLD,'white',.7))
        svg.append(dot(x(i),y(v),3.5,NEW,'white',.7))
    svg.append(text(w/2,212,'30 条导航按各自旧值从低到高排列',GRAY,'middle'))
    return plot(w,h,svg,title)


def limits(baseline, current, old, new):
    su=baseline['suites']['static']
    sn=current['suites']['static']
    error=scatter(old,new,'effective_error_m',10,100,80,'静态最大有效偏差')
    jerk=scatter(old,new,'jerk_rms',.22,1,2,'静态平面 jerk RMS')
    content=legend((OLD,'原 F04'),(NEW,'实验配置 245'),(OK,'原判据'))+f"""
      <div class="twocol">
       <figure class="box"><h2>各条最大有效偏差 · cm</h2>{error}
        <figcaption>超过 10 cm 的路线从 {su['over10']} 条降到 {sn['over10']} 条。中途换目标的制动前移单列，含该段的原始最大偏差为 {cm(sn['max_offset_m'])} cm。</figcaption></figure>
       <figure class="box"><h2>各条平面 jerk RMS · m/s³</h2>{jerk}
        <figcaption>均值从 {su['mean_jerk']:.3f} 降至 {sn['mean_jerk']:.3f}，降低 {(1-sn['mean_jerk']/su['mean_jerk'])*100:.1f}%。30 条均高于 0.22，严格通过的 2 条均是保护停车。</figcaption></figure>
      </div>
      <div class="note risk">剩余问题　峰值集中在起步和轮组对齐后的再加速。加大平滑惩罚曾导致横穿时触发硬停。本版保留当前动态余量和全部 30 条超限记录。</div>
      <div class="note">验证边界　离线闭环采用理想与有限执行器模型，仅覆盖给定地图、时序和传感假设。多种时钟复用同一场景，无法据此估算真实碰撞概率。实车默认配置保持原样。</div>"""
    return article('跟踪误差进入 10 cm，jerk 仍高于原标准',
        '每条竖线连接同一场景的两次实测。原 F04 四条停滞记录较短，比较范围为各自实际运行全程。',content,
        '本机 · 严格判据',6)


def render(local, ipc, base, folder, out):
    device='ipc' if ipc is not None else 'local'
    data={k:load(folder/(k+'_summary.json')) for k in {'baseline','local',device}}
    cases={k:{(r['suite'],r['name']):r for r in table(folder/(k+'_cases.csv'))} for k in data}
    this=data[device]
    pages=[intro(data['baseline'],data['local']),stalls(base,local,cases['local']),
           encounters(ipc or local,device,cases[device],this,table(folder/'gate_passages.csv')),
           recoveries(ipc or local,device,cases[device],this,table(folder/(device+'_recovery.csv'))),
           timing(device,this),limits(data['baseline'],data['local'],cases['baseline'],cases['local'])]
    css=Path(__file__).with_suffix('.css').read_text()
    out.parent.mkdir(exist_ok=True,parents=True)
    out.write_text('<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width,initial-scale=1">'
        '<title>NeuPAN C++ 高速导航 · 离线验证简报</title>'
        '<style>'+css+'</style><main>'+''.join(pages)+'</main></html>')
    print('Brief',device,len(pages),out)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--local',type=Path,default=E/'final/candidate245')
    p.add_argument('--ipc',type=Path)
    p.add_argument('--baseline',type=Path,default=E/'baseline')
    p.add_argument('--tables',type=Path,default=OUT)
    p.add_argument('--out',type=Path,default=OUT/'brief.html')
    args=p.parse_args()
    render(args.local,args.ipc,args.baseline,args.tables,args.out)
