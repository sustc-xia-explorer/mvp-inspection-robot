#!/usr/bin/env python3
"""Build a self-contained offline HTML gallery for all 147 V5S replay pages."""
import argparse
import csv
import json
from pathlib import Path

FEATURED = [
    ('V5_pass_gap1500_s42', 'V5S 主测·出口右侧障碍（车靠左）'),
    ('V5_stop_gap1500_s07', 'V5S 近距停车·停稳后侧让恢复'),
    ('V5_pass_gap1500_s07', 'V5S 主测·出口对称（车靠右）'),
    ('B_crossing_v200_s42', '恢复审计·横穿 0.2 m/s seed42（清空后延后停车）'),
    ('V5_pass_gap1500_s19', 'V5S 主测·出口左侧障碍（车靠右）'),
    ('V5_pass_gap1800_s07', 'V5S 主测·1.80 m 对称'),
    ('V5_static_gap1500_s07', 'V5S 静态基础 1.50 m'),
    ('A_gap1000_s07', '静态净宽 1.0 m'),
    ('B_crossing_v400_s19', '单动态·横穿 0.4 m/s'),
    ('B_opposing_v400_s19', '单动态·对向 0.4 m/s'),
    ('B_occlusion_v400_s19', '单动态·遮挡突现'),
    ('B_reversal_v400_s19', '单动态·折返'),
    ('B_gate_v400_s19', '单动态·门洞'),
    ('B_blocked_v400_s19', '单动态·堵路后放行'),
    ('B_square_v400_s19', '单动态·方室'),
    ('C_mixed_cross_gap1000_v040_s07', '混合·1.0 m 横穿'),
    ('C_triple_stay_gap1000_s07', '混合·1.0 m 三障碍停留'),
    ('D_stay_d04_s19', '专项·前方停留 4 s 后启动'),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--replay-prefix', default='replays_147')
    parser.add_argument('--report-link', default='INDOOR_DYNAMIC_AVOIDANCE_20261214.md')
    args = parser.parse_args()
    with args.cases.open() as stream:
        raw = list(csv.DictReader(stream))
    cases = []
    for row in raw:
        name = row['name']
        cases.append(dict(
            name=name, group=row.get('group', ''), kind=row.get('kind', ''),
            seed=row.get('seed', ''), gap=row.get('gap_m', ''),
            speed=row.get('speed_label_mps', ''),
            success=row.get('success') in ('True', 'true'),
            strict=row.get('strict_success') in ('True', 'true'),
            arrival=row.get('arrival_time_s'),
            clearance=row.get('min_clearance_m'),
            steady_min=row.get('steady_min_applied'),
            below=row.get('steady_below_applied_s'),
            p99=row.get('planner_p99_ms'), pmax=row.get('planner_max_ms'),
            deadline=row.get('deadline_misses_100ms'),
            qp=row.get('qp_failures'),
            recovery=row.get('recovery_max_all_s'),
            recovery_stopped=row.get('recovery_max_s'),
            exit_side=row.get('exit_side', ''),
            replay='%s/%s/replay.html' % (args.replay_prefix, name)))
    by_name = {c['name']: c for c in cases}
    ordered = []
    for name, _ in FEATURED:
        if name in by_name and by_name[name] not in ordered:
            ordered.append(by_name[name])
    for c in sorted(cases, key=lambda x: (x['group'], x['kind'], x['name'])):
        if c not in ordered:
            ordered.append(c)
    cases = ordered
    featured = [dict(name=n, title=t, available=n in by_name)
                for n, t in FEATURED]
    data = dict(cases=cases, featured=featured)
    groups = sorted({c['group'] for c in cases if c['group']})
    kinds = sorted({c['kind'] for c in cases if c['kind']})
    seeds = sorted({str(c['seed']) for c in cases if c['seed']})
    gaps = sorted({str(c['gap']) for c in cases if c['gap']})
    html = r'''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>NeuPAN 室内动态避障离线演示 · V5S 147 例（2026-12-14）</title>
<style>
:root{--bg:#111827;--panel:#1f2937;--panel2:#273244;--line:#374151;--text:#e5e7eb;--muted:#9ca3af;--green:#22c55e;--red:#ef4444}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:14px/1.55 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
header{padding:10px 18px;border-bottom:1px solid var(--line);background:#0b1220}
h1{margin:0 0 2px;font-size:18px}h2{font-size:14px;margin:10px 0 5px}
.sub{color:var(--muted);font-size:12px}
.layout{display:grid;grid-template-columns:minmax(320px,400px) minmax(0,1fr);gap:10px;padding:10px 14px 14px}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:9px}
.controls{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin:6px 0}
select,input,button{background:var(--panel2);color:var(--text);border:1px solid var(--line);border-radius:5px;padding:5px 7px;font-size:12px}
button{cursor:pointer}button:hover{border-color:#60a5fa}button.primary{background:#1d4ed8;border-color:#3b82f6}
.featured{display:flex;flex-wrap:wrap;gap:4px;margin-top:4px}
.featured button{font-size:11px;background:#1e293b;padding:3px 6px}
#caseList{max-height:46vh;overflow:auto;border:1px solid var(--line);border-radius:6px;background:#141b29}
.case{padding:5px 7px;border-bottom:1px solid #222c3c;cursor:pointer;font-size:12px}
.case:hover{background:#1e293b}.case.active{background:#1e3a8a;border-left:3px solid #3b82f6}
.case .ok{color:var(--green)}.case .bad{color:var(--red)}
.meta{font-size:12px;color:var(--muted);margin:4px 0}
.viewer{display:flex;flex-direction:column;min-width:0}
.viewer-top{display:flex;flex-wrap:wrap;gap:6px;align-items:center;margin-bottom:6px}
.viewer-top button{padding:6px 10px}
.title{font-size:14px;font-weight:600;word-break:break-all;flex:1 1 220px}
.frame-wrap{background:#000;border:1px solid var(--line);border-radius:8px;overflow:hidden}
iframe{display:block;width:100%;height:calc(100vh - 190px);min-height:620px;border:0;background:#fff}
.badge{display:inline-block;padding:1px 6px;border-radius:9px;font-size:11px;background:#334155;margin-right:4px}
.badge.ok{background:#14532d;color:#86efac}.badge.bad{background:#7f1d1d;color:#fecaca}
.note{font-size:11px;color:var(--muted);margin-top:5px}
a{color:#93c5fd}
details{margin-top:8px;font-size:12px}summary{cursor:pointer;color:#cbd5e1}details .body{margin-top:6px;line-height:1.65}
.sw{display:inline-block;width:18px;height:0;border-top:4px solid;vertical-align:middle;margin-right:5px}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:5px;vertical-align:middle}
@media(max-width:900px){.layout{grid-template-columns:1fr}iframe{height:70vh}}
</style>
</head>
<body>
<header>
  <h1>NeuPAN 室内动态避障 · V5S mc012 全 147 例离线回放</h1>
  <div class="sub">2026-12-14 · 本地离线，无外部资源 · 成功/严格口径仅指 <b>135 s 内到达且无碰撞</b>（恢复/速度/等待另列，不代表全部达标） · <a href="__REPORT_LINK__">最终报告</a> · <a href="FIGURES_147_20261214.html">整套对照图</a></div>
</header>
<div class="layout">
  <aside>
    <div class="panel">
      <h2>筛选与精选</h2>
      <div class="controls">
        <select id="fGroup"><option value="">全部组</option>__GROUPS__</select>
        <select id="fKind"><option value="">全部类型</option>__KINDS__</select>
        <select id="fSeed"><option value="">全部 seed</option>__SEEDS__</select>
        <select id="fGap"><option value="">全部净宽</option>__GAPS__</select>
        <select id="fResult"><option value="">全部结果</option><option value="ok">成功</option><option value="bad">失败</option></select>
        <input id="fText" placeholder="搜索名称/类型...">
      </div>
      <div class="featured" id="featured"></div>
      <div class="meta" id="count"></div>
      <div id="caseList"></div>
    </div>
    <div class="panel">
      <details open>
        <summary>中文图例与说明（点击展开/收起）</summary>
        <div class="body">
          <div><span class="sw" style="border-color:#9ca3af;border-top-style:dashed"></span><b>全局路线</b>（灰色虚线）</div>
          <div><span class="sw" style="border-color:#22c55e"></span><b>局部路线</b>（绿色实线）</div>
          <div><span class="sw" style="border-color:#3b82f6"></span><b>实际车轨迹/已行驶</b>（蓝色）</div>
          <div><span class="dot" style="background:#9ca3af"></span><b>静态障碍</b>：灰墙与灰色圆盘（回放）；RViz 截图中圆柱显示为红色</div>
          <div><span class="dot" style="background:#f59e0b"></span><b>场景可移动物体</b>：橙色圆盘/轨迹，含脚本行人的静止等待时段</div>
          <div><span class="sw" style="border-color:#a855f7"></span><b>感知预测位移</b>：车端传感器确认点的速度预测箭头，不是真值</div>
          <div><span class="dot" style="border:1px solid #9ca3af;background:#111827"></span><b>确认点</b>：传感器确认的障碍表面点</div>
          <div>状态：等待通行 / 局部绕行 / 恢复接回 / <b>低速会车</b> / 制动让行 / 跟踪路线 / 到达 / 接触。原因来自 diagnostics，如“进入制动范围”“旁侧占用”“近距停车”。</div>
          <div>横向约定：+x 向右前进，+y 向上。小车自身右侧为 −y，行人面向 −x 时自身右侧为 +y；V5S 开口车靠右/靠左与行人 ±0.34 m 相反侧见报告。</div>
          <div>脚本物体：V5 组行人为仿真器内按实际车距/预计相遇时间触发的脚本参与者，不是真人模型；规划器只读传感器，不喂真值。</div>
        </div>
      </details>
    </div>
  </aside>
  <main class="viewer">
    <div class="viewer-top">
      <div class="title" id="title">请选择左侧场景</div>
      <button id="prevBtn">◀ 上一个</button>
      <button id="playBtn" class="primary">播放</button>
      <button id="nextBtn">下一个 ▶</button>
      <button id="autoBtn">自动连播</button>
      <button id="resetBtn">重置回放</button>
      <a id="openLink" href="#" target="_blank">新标签打开</a>
    </div>
    <div class="meta"><span id="badges"></span><span id="meta"></span></div>
    <div class="frame-wrap"><iframe id="frame" src="about:blank" allowfullscreen></iframe></div>
    <div class="note">播放/自动连播会重新加载当前例并自动开始；回放末帧后自动切到下一例。也可在回放内手动播放/暂停/拖动时间轴。若浏览器限制 file:// iframe，请用“新标签打开”。</div>
  </main>
</div>
<script id="cases-data" type="application/json">__DATA__</script>
<script>
const DATA=JSON.parse(document.getElementById('cases-data').textContent);
const cases=DATA.cases;
const list=document.getElementById('caseList');
const frame=document.getElementById('frame');
let filtered=[], current=-1, currentName=null, autoMode=false, seq=0;
function opt(sel,value){const o=document.createElement('option');o.value=value;o.textContent=value;sel.appendChild(o);}
function populate(){
  const feat=document.getElementById('featured');
  DATA.featured.forEach(f=>{
    if(!f.available)return;
    const b=document.createElement('button');b.textContent=f.title;b.title=f.name;
    b.onclick=()=>{clearFilters();apply();selectByName(f.name,autoMode);};
    feat.appendChild(b);
  });
}
function clearFilters(){['fGroup','fKind','fSeed','fGap','fResult'].forEach(id=>document.getElementById(id).value='');document.getElementById('fText').value='';}
function srcFor(c,autoplay){seq+=1;return c.replay+'?view='+seq+(autoplay?'#autoplay':'');}
function apply(){
  const g=document.getElementById('fGroup').value,k=document.getElementById('fKind').value,s=document.getElementById('fSeed').value,gap=document.getElementById('fGap').value,r=document.getElementById('fResult').value,t=document.getElementById('fText').value.trim().toLowerCase();
  filtered=cases.filter(c=>(!g||c.group===g)&&(!k||c.kind===k)&&(!s||String(c.seed)===s)&&(!gap||String(c.gap)===gap)&&(!r||(r==='ok')===c.success)&&(!t||(c.name+' '+c.kind+' '+c.group).toLowerCase().includes(t)));
  render();
}
function render(){
  document.getElementById('count').textContent='共 '+filtered.length+' / '+cases.length+' 例';
  list.innerHTML='';
  const idx=filtered.findIndex(c=>c.name===currentName);
  if(idx>=0){current=idx;}else if(filtered.length){select(0,false);return;}else{current=-1;currentName=null;showEmpty();return;}
  filtered.forEach((c,i)=>{
    const d=document.createElement('div');d.className='case'+(i===current?' active':'');
    const ok=c.success?'<span class="ok">到达无碰撞</span>':'<span class="bad">未到达/碰撞</span>';
    let warn='';
    if(c.recovery!==null && c.recovery!==undefined && c.recovery!=='' && Number(c.recovery)>4)warn+=' <span class="bad">恢复max '+Number(c.recovery).toFixed(2)+' s (&gt;4)</span>';
    else if(c.recovery!==null && c.recovery!==undefined && c.recovery!=='' && Number(c.recovery)>2)warn+=' <span class="bad">恢复max '+Number(c.recovery).toFixed(2)+' s (&gt;2)</span>';
    if(c.steady_min!==null && c.steady_min!==undefined && c.steady_min!=='' && Number(c.steady_min)<0.10)warn+=' <span class="bad">稳定段&lt;0.10</span>';
    d.innerHTML='<b>'+c.name+'</b> <span class="badge">'+(c.group||'')+'</span><span class="badge">'+(c.kind||'')+'</span> '+ok+warn+'<br><span style="color:#9ca3af">净距 '+(c.clearance?Number(c.clearance).toFixed(3):'N/A')+' m · 到达 '+(c.arrival?Number(c.arrival).toFixed(1):'N/A')+' s</span>';
    d.onclick=()=>select(i,autoMode);
    list.appendChild(d);
  });
}
function showEmpty(){document.getElementById('title').textContent='无匹配场景';document.getElementById('badges').innerHTML='';document.getElementById('meta').textContent='';frame.src='about:blank';const link=document.getElementById('openLink');if(link)link.href='#';}
function select(i,autoplay){if(i<0||i>=filtered.length)return;current=i;const c=filtered[i];currentName=c.name;
  document.getElementById('title').textContent=c.name+' · '+c.kind+' · seed '+c.seed;
  document.getElementById('badges').innerHTML='<span class="badge '+(c.success?'ok':'bad')+'">'+(c.success?'到达无碰撞':'未到达/碰撞')+'</span><span class="badge">信号/时间/净距核对 '+(c.strict?'通过':'未通过')+'</span>';
  let rec='N/A';if(c.recovery!==null&&c.recovery!==undefined&&c.recovery!=='')rec=Number(c.recovery).toFixed(2)+' s'+(Number(c.recovery)>4?' (>4 超限)':Number(c.recovery)>2?' (>2)':'');
  document.getElementById('meta').textContent='组 '+(c.group||'')+' · 净宽 '+(c.gap||'N/A')+' m · 标称速度 '+(c.speed||'N/A')+' m/s · 最小净距 '+(c.clearance?Number(c.clearance).toFixed(4):'N/A')+' m · 到达 '+(c.arrival?Number(c.arrival).toFixed(2):'N/A')+' s · 稳定速度最低 '+(c.steady_min?Number(c.steady_min).toFixed(4):'N/A')+' m/s · 稳定<0.10 时长 '+(c.below?Number(c.below).toFixed(2):'0')+' s · P99/max '+(c.p99?Number(c.p99).toFixed(1):'N/A')+'/'+(c.pmax?Number(c.pmax).toFixed(1):'N/A')+' ms · QP '+(c.qp||0)+' · 恢复主口径max(全部清空事件) '+rec;
  const link=document.getElementById('openLink');if(link)link.href=c.replay;
  frame.src=srcFor(c,autoplay);
  render();
}
function selectByName(name,autoplay){const i=filtered.findIndex(c=>c.name===name);if(i>=0)select(i,autoplay===undefined?autoMode:autoplay);}
function move(d,autoplay){if(!filtered.length)return;if(current<0)current=0;select((current+d+filtered.length)%filtered.length,autoplay===undefined?autoMode:autoplay);}
document.getElementById('prevBtn').onclick=()=>move(-1,false);
document.getElementById('nextBtn').onclick=()=>move(1,false);
document.getElementById('playBtn').onclick=()=>{if(current<0&&filtered.length)select(0,true);else if(current>=0)select(current,true);};
document.getElementById('resetBtn').onclick=()=>{if(current>=0)select(current,false);};
document.getElementById('autoBtn').onclick=()=>{autoMode=!autoMode;document.getElementById('autoBtn').textContent=autoMode?'停止自动连播':'自动连播';if(autoMode){if(current<0&&filtered.length)select(0,true);else if(current>=0)select(current,true);}};
window.addEventListener('message',e=>{if(!frame.contentWindow||e.source!==frame.contentWindow)return;const d=e.data;if(d&&d.type==='replay-ended'&&autoMode){move(1,true);}});
['fGroup','fKind','fSeed','fGap','fResult'].forEach(id=>document.getElementById(id).onchange=apply);
document.getElementById('fText').oninput=apply;
populate();
apply();
</script>
</body>
</html>
'''
    for placeholder, values in (('__GROUPS__', groups), ('__KINDS__', kinds),
                                ('__SEEDS__', seeds), ('__GAPS__', gaps)):
        html = html.replace(placeholder, ''.join(
            '<option value="%s">%s</option>' % (v, v) for v in values))
    html = html.replace('__REPORT_LINK__', args.report_link)
    html = html.replace('__DATA__', json.dumps(data, ensure_ascii=False))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(html)
    print('WROTE', args.output, 'cases', len(cases),
          'featured', sum(f['available'] for f in featured))


if __name__ == '__main__':
    main()
