#!/usr/bin/env python3
"""Offline reading copies for the fixed Markdown format exported by this test suite."""
import argparse
from html import escape
from pathlib import Path
import re
import shutil
from urllib.parse import urlsplit

from evidence import OUT,PKG

TITLE='NEUPAN_V11_F04_INDOOR_20261222'
MAIN_PAGES={'report':'完整报告','results':'分组统计','static32':'静态 32','matched147':'相遇 147',
            'parameters':'参数','history_static':'两机历史','zero_speed':'零速','interactions':'动作',
            'passages':'净宽','actuators':'执行器','smoothness':'平滑性','progress':'试验进度','instructions':'复现'}
CSS="""
*{box-sizing:border-box}
html{scroll-padding-top:20px}
body{margin:0;background:#f1f5f9;color:#152f49;font:16px/1.8 "Noto Sans CJK SC","Microsoft YaHei",system-ui,sans-serif;font-variant-numeric:tabular-nums}
nav{background:#102842;padding:14px 0}
nav a{color:#e6f4ff;padding:4px 7px;white-space:nowrap}
nav .selected{color:#122e47;background:#bdebe3;border-radius:4px}
nav div,main{max-width:1460px;margin:auto;width:94%}
nav div,.toc,.filter{display:flex;align-items:center;gap:6px 12px;flex-wrap:wrap;font-size:14px}
nav b{color:white;font-size:16px;letter-spacing:.05em}
a{color:#0b5fbd;text-decoration:none}
a:hover{text-decoration:underline;text-underline-offset:4px}
main{margin:22px auto;padding:26px clamp(12px,3vw,42px) 40px;background:white;border-radius:8px;box-shadow:0 2px 14px #1a3a5c0b}
h1,h2,h3{line-height:1.5}
h1{font-size:clamp(22px,2.4vw,32px);margin:4px 0 16px}
h2{font-size:21px;margin:34px 0 10px;padding-top:22px;border-top:1px solid #dce6ed}
h3{font-size:18px;margin:24px 0 8px}
p,li{max-width:76em;margin:10px 0;overflow-wrap:anywhere}
h1,h2,h3,.toc a{overflow-wrap:anywhere}
li::marker{color:#06806a}
ul{padding-left:1.5em}
.toc{background:#eff7fc;border-radius:5px;gap:3px 24px;padding:12px 16px}
.toc a{color:#205882}
code{color:#075f58;background:#ecf6f4;font-size:.92em;padding:.1em .23em;border-radius:4px;overflow-wrap:anywhere}
pre{background:#122d45;color:#e5f5ff;overflow:auto;padding:18px;border-radius:7px;line-height:1.6;font-size:14px}
pre code{color:inherit;background:none}
.scroller{overflow:auto;max-height:76vh;border-radius:6px;border:1px solid #d5e2eb;margin:12px 0 22px}
table{width:100%;font-size:14px;line-height:1.55;border-spacing:0}
th,td{white-space:nowrap;padding:8px 11px;text-align:right;border-bottom:1px solid #e0e9f1}
th{position:sticky;top:0;z-index:1;background:#deebf5;color:#153b5a;font-weight:600}
td:first-child,th:first-child{position:sticky;left:0;text-align:left}
td:first-child{background:#fafcfe}
th:first-child{z-index:2}
tr:hover td{background:#f0f8ff}
td.wide{white-space:normal;min-width:min(23em,52vw);text-align:left}
td a{font-weight:500}
.filter{justify-content:space-between;color:#546d84}
input{font:inherit;border-radius:6px;padding:6px 10px;min-width:min(340px,95%);border:1px solid #afc3d6}
footer{padding:22px 0 0;color:#486278;font-size:14px}
@media(max-width:650px){body{font-size:15px}.toc{font-size:13px}main{margin:10px auto}nav div{font-size:13px;gap:3px}td:first-child,th:first-child{position:static;max-width:42vw;white-space:normal;overflow-wrap:anywhere}th:first-child{position:sticky}td,th{font-size:13px;padding:7px}}
@media print{nav,.filter,.toc,footer{display:none}body,main{background:white;font-size:11pt;margin:0;padding:0;width:100%}.scroller{max-height:none;overflow:visible}th,td{position:static;font-size:7pt;white-space:normal;padding:3px;overflow-wrap:anywhere}td.wide{min-width:0}pre{white-space:pre-wrap}tr,h2,h3{break-inside:avoid}h2,h3{break-after:avoid}table{table-layout:fixed}}
"""
SCRIPT=r"""
for(const search of document.querySelectorAll('input')){
 const box=search.parentElement;
 const rows=Array.from(box.nextElementSibling.querySelector('tbody').rows);
 const refresh=()=>{
  let count=0;
  const words=search.value.trim().toLowerCase().split(/\s+/);
  for(const r of rows){
   const t=r.textContent.toLowerCase();
   r.hidden=!words.every(v=>t.includes(v));
   if(!r.hidden)count++;
  }
  box.querySelector('output').textContent=count+' / '+rows.length+' 行';
  box.nextElementSibling.scrollTop=0;
 };
 search.addEventListener('input',refresh);refresh();
}
"""


def read_page(name):
    return name+'-read.html'


def target(url):
    u=urlsplit(url)
    assert not (u.scheme or u.netloc or u.query),url
    f=Path(u.path)
    if f.suffix=='.md':
        label={TITLE:'report','TUNING_PROGRESS':'progress','README':'instructions'}.get(f.stem,f.stem)
        assert label in MAIN_PAGES,url
        return read_page(label)
    if f.name=='scene_clocks.py':
        return 'scene_clocks.html'
    return f.name+('#'+u.fragment if u.fragment else '')


# This is intentionally a small renderer for known, locally generated sources.
# Escape text including raw HTML and reject unexpected link schemes.
INLINE=re.compile(r"`([^`]+)`|(!?)\[([^\]]+)\]\(([^)]+)\)|\*\*([^*]+)\*\*")


def inline(line):
    before,parts=0,[]
    for m in INLINE.finditer(line):
        parts.append(escape(line[before:m.start()]))
        code,image,label,url,strong=m.groups()
        if code:
            parts.append('<code>'+escape(code)+'</code>')
        elif url:
            link=escape(target(url))
            if image:
                parts.append(f'<img style="max-width:100%" loading="lazy" alt="{escape(label)}" src="{link}">')
            else:
                parts.append(f'<a href="{link}">{escape(label)}</a>')
        else:
            parts.append('<strong>'+escape(strong)+'</strong>')
        before=m.end()
    parts.append(escape(line[before:]))
    return ''.join(parts)


def break_table(data):
    rows=[[c.strip() for c in line[1:-1].split('|')] for line in data]
    assert len(rows)>1 and all(len(r)==len(rows[0]) for r in rows),rows[:2]
    assert all(re.fullmatch(':?-+:?',c) for c in rows[1])
    out=[]
    if len(rows)>16:
        out.append('<label class="filter"><input type="search" placeholder="筛选行，多个词用空格分开"><output></output></label>')
    out.append('<div class="scroller"><table><thead><tr>')
    out.extend('<th>'+inline(c)+'</th>' for c in rows[0])
    out.append('</tr></thead><tbody>')
    for cells in rows[2:]:
        out.append('<tr>')
        for val in cells:
            longtext=len(INLINE.sub('',val))>22 and any(ord(c)>255 for c in val)
            tag='<td class="wide">' if longtext else '<td>'
            out.append(tag+inline(val)+'</td>')
        out.append('</tr>')
    out.append('</tbody></table></div>')
    return ''.join(out)



def page(src, selected, links):
    lines=src.read_text().splitlines()
    assert lines[0].startswith('# '),src
    title=escape(lines[0][2:])
    menu=[f'<a href="{read_page(k)}" class="{"selected" if k==selected else ""}">{MAIN_PAGES[k]}</a>' for k in links]
    content=[]
    toc=[]
    i=1
    while i<len(lines):
        s=lines[i].strip()
        i+=1
        if not s:
            continue
        if s.startswith('```'):
            values=[]
            while not lines[i].startswith('```'):
                values.append(lines[i])
                i+=1
            i+=1
            content.append('<pre><code>'+escape('\n'.join(values))+'</code></pre>')
        elif s.startswith('## '):
            j=len(toc)+1
            content.append(f'<h2 id="s{j}">'+inline(s[3:])+'</h2>')
            toc.append(f'<a href="#s{j}">'+inline(s[3:])+'</a>')
        elif s.startswith('### '):
            content.append('<h3>'+inline(s[4:])+'</h3>')
        elif s.startswith('|') and s.endswith('|'):
            values=[s]
            while i<len(lines) and lines[i].strip().startswith('|'):
                values.append(lines[i].strip())
                i+=1
            content.append(break_table(values))
        elif s.startswith('- '):
            values=[s]
            while i<len(lines) and lines[i].startswith('- '):
                values.append(lines[i])
                i+=1
            content.append('<ul>'+''.join('<li>'+inline(v[2:])+'</li>' for v in values)+'</ul>')
        else:
            content.append('<p>'+inline(s)+'</p>')
    jump=('<div class="toc">'+''.join(toc)+'</div>') if len(toc)>1 else ''
    return f"""<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8">
    <meta name="viewport" content="width=device-width,initial-scale=1">
    <title>{title} · NeuPAN</title><style>{CSS}</style><body id="top">
    <nav><div><b>NEUPAN</b><a href="index.html">交互回放 ↗</a><a href="brief.html">六页简报</a>{''.join(menu)}</div></nav>
    <main><h1>{title}</h1>{jump}{''.join(content)}
    <footer><a href="#top">回到页首 ↑</a>　·　<a href="index.html">按设备和场景打开回放</a></footer></main>
    <script>{SCRIPT}</script></body></html>"""


def create(folder,report):
    sources={k:folder/(k+'.md') for k in MAIN_PAGES}
    sources.update(report=report or folder.parent/(TITLE+'.md'),progress=PKG.parent/'TUNING_PROGRESS.md',
                   instructions=Path(__file__).with_name('README.md'))
    for n in ('fw_mini_speed_v11_ipc_sim.yaml','fw_mini_speed_v11_f04_indoor_sim.yaml'):
        shutil.copyfile(PKG/'test/data'/n,folder/n)
    # Render the actual clock transformation without relying on a .py file
    # association or a copy of the simulator beside the distributed pages.
    code=Path(__file__).with_name('scene_clocks.py').read_text()
    (folder/'scene_clocks.html').write_text(f"""<!doctype html><html lang="zh-CN">
    <meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
    <title>相遇时钟 · NeuPAN</title><style>{CSS}</style>
    <main><h1>高速相遇的时间变换</h1>
    <p><a href="instructions-read.html">返回复现说明</a> · <a href="passages-read.html">查看逐组对照</a>
    · <a href="clocks.html">时钟回放</a></p>
    <p>以下为仿真器加载的 <code>test/tune_v11/scene_clocks.py</code>。行人时钟在开跑前设定。
    触发型行人仍按仿真中的车辆位置作出反应。行人的真实位置、时钟和触发条件均不传给规划器。</p>
    <pre><code>{escape(code)}</code></pre></main></html>""")
    for name,src in sources.items():
        (folder/read_page(name)).write_text(page(src,name,sources))
    print('Offline reader',len(sources),'documents')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=OUT)
    p.add_argument('--report',type=Path)
    a=p.parse_args()
    create(a.out,a.report)
