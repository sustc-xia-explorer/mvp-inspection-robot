#!/usr/bin/env python3
"""Build the offline OPPOSING comparison/demo index.html (Chinese legend)."""
import argparse
import json
from pathlib import Path

VERSION_DESC = {
    'old': '旧基线：V5S mc012（moving_hold=8.0，未加 oncoming_side_buffer=0.04）',
    'A': 'OPP-A：build_opp + V6-OPPOSING（oncoming_side_buffer=0.04）',
    'B': 'OPP-B：build_opp + V6-OPPOSING-EARLY（replan_margin 0.04→0.08，12例）',
    'C': 'OPP-C 探针3例：B + clearance_margin 0.14→0.20',
    'D': 'OPP-D 探针3例：B + uncertainty 0.17→0.10',
    'E': 'OPP-E 探针3例：B + replan_margin 0.08→0.12',
    'F': 'OPP-F 探针3例：B + clearance_margin 0.14→0.12',
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--analysis-json', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--replay-prefix', default='replays')
    parser.add_argument('--recommended', default='')
    args = parser.parse_args()
    data = json.loads(args.analysis_json.read_text())
    cases = []
    for r in data:
        cases.append(dict(
            version=r['version'], name=r['name'], speed=r.get('speed_label_mps'),
            seed=r.get('seed'), group=r.get('group'), kind=r.get('kind'),
            pass_a=r.get('pass_a'), success=r.get('success'),
            arrived=r.get('arrived'), collision=r.get('collision_count'),
            minc=r.get('min_clearance_m'),
            minc_on=r.get('min_clearance_to_oncoming_m'),
            arrival=r.get('arrival_time_s'),
            main_applied=r.get('main_applied_min'),
            main_raw=r.get('main_raw_min'),
            below_s=r.get('main_below_010_applied_s'),
            below_n=r.get('main_below_010_applied_count'),
            below_raw_s=r.get('main_below_010_raw_s'),
            below_raw_n=r.get('main_below_010_raw_count'),
            stops=r.get('main_stop_count'),
            stop_longest=r.get('main_stop_longest_s'),
            stop_total=r.get('main_stop_total_s'),
            low_events=r.get('main_low_speed_events') or [],
            start_min=(r.get('start_segment') or {}).get('applied_min'),
            end_min=(r.get('end_segment') or {}).get('applied_min'),
            qp=r.get('qp_failures'), p99=r.get('planner_p99_ms'),
            pmax=r.get('planner_max_ms'),
            deadline=r.get('deadline_misses_100ms'),
            unmot=r.get('unmotivated_max_s'),
            cross=r.get('max_cross_track_m'), max_y=r.get('max_abs_y_m'),
            path_ratio=r.get('path_length_ratio'),
            oncoming=r.get('oncoming'), notes=r.get('failure_notes'),
            tf_laser=r.get('tf_laser_ratio'), tf_base=r.get('tf_base_ratio'),
            bag_ok=bool(r.get('bag_required_ok') and
                        not r.get('bag_missing_topics')),
            replay='%s/%s/%s/replay.html' % (args.replay_prefix, r['version'],
                                             r['name'])))
    versions = sorted({c['version'] for c in cases},
                      key=lambda v: ({'old': 0, 'A': 1, 'B': 2}.get(v, 9), v))
    speeds = sorted({float(c['speed']) for c in cases if c['speed'] is not None})
    seeds = sorted({int(c['seed']) for c in cases if c['seed'] is not None})
    hist = []
    for c in cases:
        for e in c['low_events']:
            hist.append((c['version'], c['name'], e['start'], e['end'],
                         e.get('applied_min'), e.get('raw_min'),
                         e.get('stop'), e.get('reasons')))
    payload = dict(cases=cases, versions=versions, version_desc=VERSION_DESC,
                   recommended=args.recommended)
    html = r'''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>OPPOSING 专项离线回放与对照 · 2026-12-15</title>
<style>
:root{--bg:#111827;--panel:#1f2937;--panel2:#273244;--line:#374151;--text:#e5e7eb;--muted:#9ca3af}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:14px/1.55 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
header{padding:10px 18px;border-bottom:1px solid var(--line);background:#0b1220}
h1{margin:0 0 2px;font-size:18px}h2{font-size:14px;margin:9px 0 5px}
.sub{color:var(--muted);font-size:12px}a{color:#93c5fd}
.layout{display:grid;grid-template-columns:minmax(350px,430px) minmax(0,1fr);gap:10px;padding:10px 14px}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:9px;margin-bottom:10px}
.controls{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin:5px 0}
select,input,button{background:var(--panel2);color:var(--text);border:1px solid var(--line);border-radius:5px;padding:5px 7px;font-size:12px}
button{cursor:pointer}button:hover{border-color:#60a5fa}button.primary{background:#1d4ed8;border-color:#3b82f6}
#caseList{max-height:40vh;overflow:auto;border:1px solid var(--line);border-radius:6px;background:#141b29}
.case{padding:5px 7px;border-bottom:1px solid #222c3c;cursor:pointer;font-size:12px}
.case:hover{background:#1e293b}.case.active{background:#1e3a8a;border-left:3px solid #3b82f6}
.ok{color:#86efac}.bad{color:#fecaca}.warn{color:#fcd34d}
.badge{display:inline-block;padding:1px 5px;border-radius:9px;font-size:11px;background:#334155;margin-right:4px}
.badge.ok{background:#14532d;color:#86efac}.badge.bad{background:#7f1d1d;color:#fecaca}
.viewer-top{display:flex;flex-wrap:wrap;gap:6px;align-items:center;margin-bottom:5px}
.viewer-top button{padding:6px 9px}.title{font-size:14px;font-weight:600;flex:1 1 220px;word-break:break-all}
iframe{display:block;width:100%;height:calc(100vh - 200px);min-height:610px;border:0;background:#fff;border-radius:8px}
.meta{font-size:12px;color:#cbd5e1;margin:4px 0;white-space:pre-wrap;line-height:1.65}
.note{font-size:11px;color:var(--muted);margin-top:5px}
details{font-size:12px}details .body{margin-top:5px;line-height:1.7}
.sw{display:inline-block;width:18px;height:0;border-top:4px solid;vertical-align:middle;margin-right:5px}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:5px;vertical-align:middle}
@media(max-width:900px){.layout{grid-template-columns:1fr}}
</style>
</head>
<body>
<header>
  <h1>OPPOSING 专项离线入口 · 旧基线 / OPP-A / OPP-B / C–F 细调探针</h1>
  <div class="sub">2026-12-15 · 仅原 B_opposing 12 例（4 速度 × 3 seed），综合仍暂停 · 本地离线回放/对照，无外部资源 · <a href="OPP_A.md">OPP_A.md</a> · <a href="OPP_DONE.md">OPP_DONE.md</a> · <a href="OPP_TUNED.md">OPP_TUNED.md</a> · <a href="opposing_analysis.md">分析汇总</a> · <a href="opposing_compare.csv">对照 CSV</a></div>
</header>
<div class="layout">
  <aside>
    <div class="panel">
      <h2>筛选（版本 / 速度 / seed）</h2>
      <div class="controls">
        <select id="fVersion"><option value="">全部版本</option></select>
        <select id="fSpeed"><option value="">全部速度</option></select>
        <select id="fSeed"><option value="">全部 seed</option></select>
        <select id="fResult"><option value="">全部结果</option><option value="ok">通过</option><option value="bad">未通过</option></select>
      </div>
      <div class="controls" style="grid-template-columns:1fr">
        <select id="fNotes"><option value="">全部（含失败/警告）</option><option value="pass">仅通过</option><option value="fail">仅未通过</option><option value="collision">仅碰撞</option><option value="stop">仅主区间停车</option></select>
      </div>
      <div class="note" id="count"></div>
      <div id="caseList"></div>
    </div>
    <div class="panel">
      <details open>
        <summary>中文图例与判据说明</summary>
        <div class="body">
          <div><span class="sw" style="border-color:#9ca3af;border-top-style:dashed"></span>全局路线（灰虚线）；<span class="sw" style="border-color:#22c55e"></span>局部路线/绕行（绿实线）；<span class="sw" style="border-color:#3b82f6"></span>实际车轨迹（蓝）</div>
          <div><span class="dot" style="background:#9ca3af"></span>静态障碍（墙/椅子，回放灰色；RViz 红柱）；<span class="dot" style="background:#f59e0b"></span>场景可移动物体（橙色，含静止等待时段；此处为对向行人）</div>
          <div><span class="sw" style="border-color:#a855f7"></span>感知预测位移（车端传感器估计，非真值）；<span class="dot" style="border:1px solid #9ca3af;background:#111827"></span>确认点</div>
          <div>状态文字：等待通行/局部绕行/恢复接回/低速会车/制动让行/跟踪路线/到达/接触；原因来自 diagnostics（如 search_budget_exhausted、start_inside_stop_clearance、crossing_occupied、no_forward_route_in_window 等）。</div>
          <div><b>判据</b>：主区间 = 首次 applied_v≥0.10 到到达前最后一次 ≥0.10（中间等待/刹车/重新起步全部计入，不得截掉）；通过需主区间 feedback applied 全程 ≥0.10（无 &lt;0.10 点/时长、无 &lt;0.01 停车）、到达无碰撞、真实最小净距 ≥0.10 m。raw 最小、起终点段、QP、卡死、规划 P99/max、相遇位姿/车速、TF/bag 单列。<b>“未通过”不等于碰撞</b>；碰撞/未到达单列。</div>
          <div>起终点单列：初始候车与加速段、终点制动与停稳段不计入主区间；表中“主区间最低 applied/raw”只统计首末 ≥0.10 之间。回放为正常 `export_dynamic_replay.py` 导出；自动播放切换使用 `?view=N#autoplay` 与 `replay-ended` postMessage（同 147 演示）。</div>
        </div>
      </details>
    </div>
  </aside>
  <main>
    <div class="viewer-top">
      <div class="title" id="title">请选择左侧场景</div>
      <button id="prevBtn">◀ 上一个</button>
      <button id="playBtn" class="primary">播放</button>
      <button id="nextBtn">下一个 ▶</button>
      <button id="autoBtn">自动连播</button>
      <button id="resetBtn">重置</button>
      <a id="openLink" href="#" target="_blank">新标签打开</a>
    </div>
    <div><span id="badges"></span><span id="metaShort"></span></div>
    <div class="meta" id="meta"></div>
    <iframe id="frame" src="about:blank" allowfullscreen></iframe>
  </main>
</div>
<script id="data" type="application/json">__DATA__</script>
<script>
const DATA=JSON.parse(document.getElementById('data').textContent);
const cases=DATA.cases;
let filtered=[], current=-1, currentName=null, autoMode=false, seq=0;
const list=document.getElementById('caseList'), frame=document.getElementById('frame');
function fill(id,values,labeler){const s=document.getElementById(id);values.forEach(v=>{const o=document.createElement('option');o.value=String(v);o.textContent=labeler?labeler(v):String(v);s.appendChild(o);});}
fill('fVersion',DATA.versions,v=>v+' · '+(DATA.version_desc[v]||''));
fill('fSpeed',[...new Set(cases.map(c=>String(c.speed)))].sort((a,b)=>a-b));
fill('fSeed',[...new Set(cases.map(c=>String(c.seed)))].sort((a,b)=>a-b));
function srcFor(c,autoplay){seq+=1;return c.replay+'?view='+seq+(autoplay?'#autoplay':'');}
function apply(){
 const v=document.getElementById('fVersion').value,s=document.getElementById('fSpeed').value,sd=document.getElementById('fSeed').value,r=document.getElementById('fResult').value,n=document.getElementById('fNotes').value;
 filtered=cases.filter(c=>(!v||c.version===v)&&(!s||String(c.speed)===s)&&(!sd||String(c.seed)===sd)&&(!r||(r==='ok')===!!c.pass_a)&&(!n||(n==='pass'?!!c.pass_a:n==='fail'?!c.pass_a:n==='collision'?(c.collision>0):(c.stops>0))));
 render();
}
function render(){
 document.getElementById('count').textContent='共 '+filtered.length+' / '+cases.length+' 例';
 list.innerHTML='';
 const idx=filtered.findIndex(c=>c.version+'__'+c.name===currentName);
 if(idx>=0)current=idx;else if(filtered.length){select(0,false);return;}else{current=-1;currentName=null;showEmpty();return;}
 filtered.forEach((c,i)=>{
  const d=document.createElement('div');d.className='case'+(i===current?' active':'');
  const st=c.pass_a?'<span class="ok">通过</span>':'<span class="bad">未通过</span>';
  const coll=c.collision>0?' <span class="bad">碰撞 '+c.collision+'</span>':'';
  const slows=c.main_applied!==null&&c.main_applied<0.10?(' <span class="warn">最低 '+Number(c.main_applied).toFixed(3)+'</span>'):'';
  d.innerHTML='<b>'+c.name+'</b> <span class="badge">'+c.version+'</span> '+st+coll+slows+'<br><span style="color:#9ca3af">v='+c.speed+' m/s · seed '+c.seed+' · 净距 '+(c.minc!==null?Number(c.minc).toFixed(3):'N/A')+' m · 停车 '+(c.stops||0)+'</span>';
  d.onclick=()=>select(i,autoMode);list.appendChild(d);
 });
}
function showEmpty(){document.getElementById('title').textContent='无匹配场景';document.getElementById('badges').innerHTML='';document.getElementById('metaShort').textContent='';document.getElementById('meta').textContent='';frame.src='about:blank';document.getElementById('openLink').href='#';}
function lowText(c){
 if(!c.low_events||!c.low_events.length)return '主区间无 <0.10 低速/停车事件。';
 return c.low_events.map(e=>{const rs=e.reasons||{};const parts=[];for(const k of ['motion_phase','avoidance_state','strategy','stop_reason','local_avoidance_reason']){const m=rs[k]||{};const ks=Object.keys(m);if(ks.length)parts.push(k+'='+ks.map(x=>x+':'+m[x]).join(','));}
 return e.start.toFixed(2)+'–'+e.end.toFixed(2)+' s（applied 最低 '+Number(e.applied_min).toFixed(3)+(e.stop?'，<0.01 停车':'')+'）：'+(parts.join('；')||'无诊断记录');}).join('\n');
}
function select(i,autoplay){
 if(i<0||i>=filtered.length)return;current=i;const c=filtered[i];currentName=c.version+'__'+c.name;
 document.getElementById('title').textContent=c.version+' · '+c.name+' · v='+c.speed+' m/s · seed '+c.seed;
 document.getElementById('badges').innerHTML='<span class="badge '+(c.pass_a?'ok':'bad')+'">'+(c.pass_a?'通过':'未通过')+'</span><span class="badge '+(c.success&&c.collision===0?'ok':'bad')+'">'+(c.success&&c.collision===0?'到达无碰撞':'未到达/碰撞')+'</span>';
 document.getElementById('metaShort').textContent=' 净距 '+(c.minc!==null?Number(c.minc).toFixed(4):'N/A')+' m（到人 '+(c.minc_on!==null?Number(c.minc_on).toFixed(4):'N/A')+'）· 到达 '+(c.arrival!==null?Number(c.arrival).toFixed(1):'N/A')+' s · QP '+(c.qp||0)+' · P99/max '+(c.p99!==null?Number(c.p99).toFixed(1):'N/A')+'/'+(c.pmax!==null?Number(c.pmax).toFixed(1):'N/A')+' ms';
 const oc=c.oncoming||{};const cl=oc.closest||{};const vp=cl.vehicle||{};const op=cl.oncoming||{};
 const lines=[
  '主区间最低 applied='+(c.main_applied!==null?Number(c.main_applied).toFixed(4):'N/A')+' m/s，raw='+(c.main_raw!==null?Number(c.main_raw).toFixed(4):'N/A')+' m/s；applied <0.10：'+(c.below_s!==null?Number(c.below_s).toFixed(2):'N/A')+' s / '+c.below_n+' 点；raw <0.10：'+(c.below_raw_s!==null?Number(c.below_raw_s).toFixed(2):'N/A')+' s / '+c.below_raw_n+' 点',
  '主区间实际 <0.01 停车：'+(c.stops||0)+' 次，最长 '+(c.stop_longest!==null?Number(c.stop_longest).toFixed(2):'0')+' s，总 '+(c.stop_total!==null?Number(c.stop_total).toFixed(2):'0')+' s；起点段 applied 最低 '+(c.start_min!==null?Number(c.start_min).toFixed(4):'N/A')+'，终点段 '+(c.end_min!==null?Number(c.end_min).toFixed(4):'N/A'),
  '超时/卡死/偏移：>100ms '+c.deadline+' 帧；无理由卡死最长 '+(c.unmot||0)+' s；最大横偏 '+(c.cross!==null?Number(c.cross).toFixed(3):'N/A')+' m；|y|max '+(c.max_y!==null?Number(c.max_y).toFixed(3):'N/A')+' m；路径比 '+(c.path_ratio!==null?Number(c.path_ratio).toFixed(3):'N/A')+'；TF laser/base '+c.tf_laser+'/'+c.tf_base+'；bag '+(c.bag_ok?'OK':'缺项'),
  '对向相遇：'+((oc.true_opposing_encounter)?'真实对向相遇':'否/未确认')+'；closest t='+(cl.time_s!==undefined?cl.time_s:'N/A')+' s，车 ('+(vp.x!==undefined?vp.x:'')+','+(vp.y!==undefined?vp.y:'')+') yaw='+(vp.yaw!==undefined?vp.yaw:'')+' applied='+(vp.applied_v!==undefined?vp.applied_v:'')+' raw='+(vp.raw_v!==undefined?vp.raw_v:'')+'；行人 ('+(op.x!==undefined?op.x:'')+','+(op.y!==undefined?op.y:'')+') vx='+(op.vx!==undefined?op.vx:'')+' vy='+(op.vy!==undefined?op.vy:'')+'；中心距 '+(cl.center_distance_m!==undefined?cl.center_distance_m:'')+' m，矩形-圆净距 '+(cl.rectangle_circle_clearance_m!==undefined?cl.rectangle_circle_clearance_m:'')+' m；interaction_before_pass='+oc.interaction_before_pass,
  '低速/停车原因：\n'+lowText(c),
  '失败/说明：'+((c.notes&&c.notes.length)?c.notes:'无')
 ];
 document.getElementById('meta').textContent=lines.join('\n');
 const link=document.getElementById('openLink');if(link)link.href=c.replay;
 frame.src=srcFor(c,autoplay);
 render();
}
document.getElementById('fVersion').onchange=apply;document.getElementById('fSpeed').onchange=apply;document.getElementById('fSeed').onchange=apply;document.getElementById('fResult').onchange=apply;document.getElementById('fNotes').onchange=apply;
document.getElementById('prevBtn').onclick=()=>{if(filtered.length)select((current-1+filtered.length)%filtered.length,false)};
document.getElementById('nextBtn').onclick=()=>{if(filtered.length)select((current+1)%filtered.length,false)};
document.getElementById('playBtn').onclick=()=>{if(current>=0)select(current,true);else if(filtered.length)select(0,true)};
document.getElementById('resetBtn').onclick=()=>{if(current>=0)select(current,false)};
document.getElementById('autoBtn').onclick=()=>{autoMode=!autoMode;document.getElementById('autoBtn').textContent=autoMode?'停止自动连播':'自动连播';if(autoMode&&filtered.length)select(current<0?0:current,true)};
window.addEventListener('message',e=>{if(!frame.contentWindow||e.source!==frame.contentWindow)return;const d=e.data;if(d&&d.type==='replay-ended'&&autoMode&&filtered.length)select((current+1)%filtered.length,true);});
apply();
if(DATA.recommended){const rec=cases.find(c=>c.version===DATA.recommended&&c.pass_a);if(rec){currentName=rec.version+'__'+rec.name;apply();}}
</script>
</body>
</html>
'''
    html = html.replace('__DATA__', json.dumps(payload, ensure_ascii=False))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(html)
    print('WROTE', args.output, 'cases', len(cases))


if __name__ == '__main__':
    main()
