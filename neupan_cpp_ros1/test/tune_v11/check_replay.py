#!/usr/bin/env python3
"""Render the offline telemetry replay with a disposable headless Firefox profile."""
import base64
import csv
import json
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import time
import urllib.request
import urllib.error


def verify(root, out, tags):
    driver = shutil.which("firefox.geckodriver") or shutil.which("geckodriver")
    if not driver:
        raise SystemExit("Firefox and geckodriver are required")
    out.mkdir(parents=True, exist_ok=True)
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        base = 'http://127.0.0.1:' + str(sock.getsockname()[1])

    def req(path, data=None, method=None):
        request = urllib.request.Request(
            base + path, None if data is None else json.dumps(data).encode(),
            {'Content-Type': 'application/json'}, method=method)
        try:
            with opener.open(request, timeout=200) as res:
                return json.load(res)['value']
        except urllib.error.HTTPError as err:
            raise RuntimeError(err.read().decode()[:1100]) from err

    def js(code):
        return req(sid+'/execute/sync', {'script': code, 'args': []})

    def shot(key, el='plots'):
        info = req(sid+'/element', {'using': 'css selector', 'value': '#'+el})
        ref = next(iter(info.values()))
        data = req(sid+'/element/'+ref+'/screenshot')
        (out/(tag+'_'+key+'.png')).write_bytes(base64.b64decode(data))

    args = [driver, '--host', '127.0.0.1', '--port', base.split(':')[-1]]
    with (out/('_'.join(tags)+'_geckodriver.log')).open('w') as log:
        proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
    sid = None
    try:
        for _ in range(120):
            try:
                if req('/status')['ready']:
                    break
            except (OSError, RuntimeError):
                time.sleep(.12)
            if proc.poll() is not None:
                raise RuntimeError('driver exited')
        prefs = {'browser.shell.checkDefaultBrowser':False, 'browser.startup.page':0,
                 'datareporting.healthreport.uploadEnabled':False, 'app.normandy.enabled':False}
        capabilities = {'browserName':'firefox', 'moz:firefoxOptions':{'args':['-headless'], 'prefs':prefs}}
        response = req('/session', {'capabilities':{'alwaysMatch':capabilities}})
        sid = '/session/'+response['sessionId']
        print('Firefox', response['capabilities']['browserVersion'], flush=True)
        req(sid+'/window/rect', {'width':1300, 'height':1410})
        req(sid+'/timeouts', {'script':170000})
        if tags==['reader']:
            documents=sorted(root.glob('*-read.html'))
            assert len(documents)==13
            documents.append(root/'scene_clocks.html')
            for path in documents:
                req(sid+'/window/rect', {'width':1400, 'height':1150})
                req(sid+'/url', {'url':path.resolve().as_uri()})
                rows,issue=js("""
                const rows=document.querySelectorAll('tbody tr').length;
                for(const search of document.querySelectorAll('input')){
                  const body=search.parentElement.nextElementSibling.querySelector('tbody');
                  search.value='__no_matches__';search.dispatchEvent(new Event('input'));
                  if([...body.rows].some(r=>!r.hidden))return [rows,'filter'];
                  search.value='';search.dispatchEvent(new Event('input'));
                  if([...body.rows].some(r=>r.hidden))return [rows,'reset'];
                }
                return [rows,document.documentElement.scrollWidth>window.innerWidth+1?'overflow':''];
                """)
                assert not issue,(path,issue)
                if path.name=='scene_clocks.html':
                    assert js("return document.querySelector('pre code').textContent")==Path(__file__).with_name('scene_clocks.py').read_text()
                req(sid+'/window/rect', {'width':430,'height':920})
                assert js("return document.documentElement.scrollWidth<=window.innerWidth+1"),path
                print(path.name,rows,flush=True)
            return
        for tag in tags:
            assert (root / (tag+'.html')).exists(),tag
            if tag=='index':
                req(sid+'/window/rect', {'width':1440, 'height':1790})
            req(sid+'/url', {'url':(root/(tag+'.html')).resolve().as_uri()})
            time.sleep(.45)
            if tag == 'brief':
                assert len(tags) == 1
                boxes = js("""
                  return Array.from(document.querySelectorAll('article'),e=>
                   [e.offsetWidth,e.scrollWidth,e.scrollHeight, e.querySelectorAll('svg').length]);
                """)
                print('Brief',boxes,flush=True)
                assert len(boxes)==6 and all(a==b and h<=792 for a,b,h,n in boxes)
                assert sum(r[-1] for r in boxes)==10
                # Firefox resolves file: URLs to the build machine. Keep the
                # relative links in HTML only and make the PDF self-contained.
                js("""
                  for(const a of document.querySelectorAll('a')){
                    a.removeAttribute('href');
                    a.textContent = a.closest('footer')?'离线回放入口　index.html':
                                   a.textContent.replace(' ↗','');
                    a.style.color='inherit';
                  }
                  const lead=document.querySelectorAll('.lead')[1];
                  lead.textContent=lead.textContent.replace('点击场景名查看逐帧对照','在回放页按场景名查看逐帧对照');
                """)
                raw = req(sid+'/print', dict(background=True, orientation='landscape',
                        page=dict(width=21,height=29.7), shrinkToFit=False, scale=1.,
                        margin=dict(top=0,right=0,bottom=0,left=0)))
                pdf = base64.b64decode(raw)
                assert pdf.startswith(b'%PDF')
                (root/'brief.pdf').write_bytes(pdf)
                req(sid+'/window/rect', {'width':430, 'height':920})
                time.sleep(.25)
                assert js("return document.documentElement.scrollWidth<=window.innerWidth+1")
                return
            print(tag, js("return [document.title,document.getElementById('name').innerText]"),flush=True)
            if tag=='index':
                test_index(js,shot,out)
            else:
                test_page(js, shot, tag, out)
        req(sid+'/window/rect', {'width':430, 'height':920})
        time.sleep(.25)
        assert js("return document.documentElement.scrollWidth<=window.innerWidth+1")
        shot('mobile','story' if tag=='index' else 'stage')
    finally:
        if sid:
            try:
                req(sid, method='DELETE')
            except (OSError, RuntimeError):
                pass
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def test_index(js,shot,out):
    shot('overview','stage')
    shot('story','story')
    result=js("""
    const el=k=>document.getElementById(k);
    const set=(k,v)=>{el(k).value=v;el(k).dispatchEvent(new Event(k==='find'?'input':'change'))};
    const count=()=>el('rows').rows.length;
    const hasIpc=!!el('ipc'),start=count();
    const links=Array.from(el('samples').children,a=>a.href);
    if(hasIpc)el('local').click();
    el('still').click();
    const movingCheck=[count(),el('suite').value,el('rows').querySelector('a')?.hash||''];
    set('suite','speed');set('condition','late');
    const longReturn=Array.from(el('rows').rows,r=>r.cells[0].textContent);
    set('suite','matched');el('reset').click();
    set('condition','oldfail');const prior=count();
    set('condition','collision');const collisions=count();
    el('baseline').click();const oldCollisions=count();
    el('local').click();el('reset').click();
    set('suite','static');set('find','random 14891');
    const found=[count(),el('rows').rows[0].cells[0].textContent];
    el('reset').click();set('condition','fail');const strict=count();
    el('reset').click();set('condition','rawzero');const raw=count();
    el('reset').click();set('condition','stall');const stall=count();
    el('reset').click();set('sort','gap');
    const nearest=el('rows').rows[0].cells[0].textContent;
    let trials=0;const broken=[];
    for(const dev of Array.from(el('host').children)){
      dev.click();
      for(const k of Array.from(el('suite').options,o=>o.value)){
        set('suite',k);
        for(const row of el('rows').rows){
          const link=row.cells[0].querySelector('a');
          if(!link||!link.hash.includes('n='+link.textContent))broken.push(row.cells[0].textContent);
          trials++;
        }
      }
    }
    el(hasIpc?'ipc':'local').click();set('suite','matched');el('reset').click();
    return {hasIpc,start,links,prior,collisions,oldCollisions,found,strict,raw,stall,nearest,trials,broken,movingCheck,longReturn}
    """)
    assert result['start']==147 and result['prior']==35,result
    assert result['collisions']==0 and result['oldCollisions']==6,result
    assert result['found']==[1,'random_14891'] and result['strict']==30,result
    assert result['raw']==6 and result['stall']==0,result
    assert result['movingCheck'][:2]==[5,'lag'] and 't=' in result['movingCheck'][2],result
    assert result['longReturn']==['atrium_42'],result
    assert result['nearest']=='tight_rotation_hold' and len(result['links'])==16,result
    from evidence import COUNTS
    expected=sum(COUNTS.values())*(1+int(result['hasIpc']))
    assert not result['broken'] and result['trials']==expected+COUNTS['static']+COUNTS['matched'],result
    result['links']=[l.rsplit('/',1)[-1] for l in result['links']]
    (out/'index_checks.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print('index',result['trials'],'trials, filters and links OK',flush=True)


def test_page(js, shot, tag, out):
    cause=js("""
    return ['name','v','dune','ms','result'].map(k=>document.getElementById(k).textContent)
    """)
    assert all(cause),cause
    def run(script):
        return js("""
        const el=id=>document.getElementById(id);
        const set=(id,v)=>{el(id).value=v;el(id).dispatchEvent(new Event(id=='clock'||id=='find'?'input':'change'))};
        const colors=()=>{
          const cv=el('map'),p=cv.getContext('2d').getImageData(0,0,cv.width,cv.height).data;
          let future=0,past=0,green=0;
          for(let k=0;k<p.length;k+=4){
            if(p[k]===132&&p[k+1]===184&&p[k+2]===237)future++;
            if(p[k]===18&&p[k+1]===99&&p[k+2]===216)past++;
            if(p[k]===0&&p[k+1]===132&&p[k+2]===105)green++;
          }
          return {future,past,green}
        };
        """+script)
    shot('start','stage')
    c=run("return colors()")
    assert c['future']>8, (tag,c)
    run("window.replayErrors=[];window.addEventListener('error',e=>window.replayErrors.push(e.message));el('play').click()")
    for _ in range(30):
        time.sleep(.14)
        if run("return +el('clock').value")>=2:
            break
    playback=run("el('play').click();return [+el('clock').value,el('play').textContent,window.replayErrors]")
    print('playback',playback,flush=True)
    assert playback[0]>=2 and not playback[2], playback
    r=run("set('clock',Math.round(.7*el('clock').max));return [colors(),el('obs').textContent]")
    assert r[0]['past']>8 and r[1] not in ('载入中','未记录'),r
    shot('seek','stage')
    if tag=='replay':
        run("set('suite','static');set('scenario','hard_90_double');set('clock',60)")
        time.sleep(.15)
        shot('corner','stage')
        shot('overview','dashboard')
        assert run("return el('name').textContent")=='hard_90_double'
        c=run("""
        set('scenario','random_14891');el('before').click();set('chartMode','time');
        set('clock',65);return [el('comparison').innerText,el('timeKey').hidden,
          el('device').value,Array.from(el('device').options,o=>o.value)]
        """)
        assert '未到达' in c[0] and not c[1],c
        if c[2]=='工控机' and 'F04-IPC' in c[3]:
            assert '工控机' in c[0],c
        time.sleep(.18)
        shot('compare','dashboard')
        peak=run("""
        set('chartMode','smooth');el('jumpPeak').click();
        return [el('smoothType').textContent,el('smoothKey').hidden,el('frameJerk').textContent,
                +el('clock').value, getComputedStyle(el('timeKey')).display]
        """)
        assert peak[0]=='平面模长' and not peak[1] and '—' not in peak[2] and peak[3]>0 and peak[4]=='none',peak
        shot('jerk','dashboard')
        run("el('before').click();set('chartMode','speed')")
        ok=run("""
        set('find','random 14891');
        const n=el('scenario').length;set('find','');
        set('scenario','unknown_rear_hold');
        const label=el('state').innerText;
        set('suite','matched');set('scenario','B_reversal_v800_s07');
        el('stop').click();const t=+el('clock').value;
        el('resume').click();
        return [n,label,t,+el('clock').value]
        """)
        assert ok[0]==1 and ok[1]=='保护停车' and ok[2] and ok[3],ok
        time.sleep(.15)
        shot('release','stage')
        run("set('device','F04');set('suite','static');set('scenario','bar_auto_180')")
        shot('stall','stage')
        run("set('device',el('device').options[0].value);set('suite','matched')")
    if tag=='clocks':
        values=run("""
        set('suite','paced');set('clock',0);
        const first=el('wallPeriod').textContent;
        set('clock',12);set('chartMode','time');
        return [first,el('wall').hidden,...['wallPeriod','wallWork','wallCall'].map(k=>+el(k).textContent)]
        """)
        assert values[0]=='—' and not values[1] and min(values[2:])>0,values
        shot('paced','dashboard')
        run("set('chartMode','speed');set('suite','original')")
        assert run("return el('wall').hidden")
    if tag=='actuators':
        steering=run("""
        set('device','本机');set('suite','lag');set('scenario','B_occlusion_v200_s19');set('clock',65);
        return [el('executing').textContent,+el('target').textContent,+el('v').textContent,+el('cmd').textContent]
        """)
        assert steering[0]=='轮组对齐' and steering[1]>.14 and steering[2]==0 and steering[3]>.14,steering
        time.sleep(.15)
        shot('alignment','dashboard')
        run("set('suite','lag');set('scenario','B_occlusion_v200_s07');el('stop').click()")
        assert run("return el('occupykey').textContent")=='真值通道状态'
        time.sleep(.15)
        shot('occlusion','dashboard')
        check=run("""
        set('suite','lag-speed');set('scenario','block_7');el('near').click();
        return [el('occupykey').textContent,el('occupied').textContent,
                document.body.textContent.includes('回算恢复用时'), +el('clock').value]
        """)
        assert '回算' in check[0] and check[1] in ('占用','清空') and check[2] and check[3]>0,check
        time.sleep(.15)
        shot('block','dashboard')
        initial,peak=run("""
        set('chartMode','smooth');set('clock',0);
        const init=el('frameJerk').textContent;el('jumpPeak').click();
        const peak=el('smoothType').textContent+el('frameJerk').textContent;
        set('chartMode','speed');return [init,peak]
        """)
        assert '—' in initial and '纵向绝对值' in peak and '—' not in peak,(initial,peak)
    if tag=='phase':
        run("set('suite','phase-lag');set('scenario','p1200_cross60_7');el('near').click()")
        assert '1.200 s' in run("return el('code').textContent")
        time.sleep(.15)
        shot('cross','dashboard')
    if tag=='occluded':
        run("set('suite','dense');set('scenario','p1500_occlusion_42');el('near').click()")
        assert '1.500 s' in run("return el('code').textContent")
        time.sleep(.15)
        shot('hidden','dashboard')
    result=run("""
    const sz=el('map').style;
    sz.height='310px';sz.width='485px';
    let count=0,holds=0,missing=[],min=1e7,initial=el('device').value;
    for (const dev of Array.from(el('device').options,x=>x.value)){
      set('device',dev);
      for(const g of Array.from(el('suite').options,x=>x.value)){
        set('suite',g);
        for(const trial of Array.from(el('scenario').options,x=>x.value)){
          set('scenario',trial);count++;
          if(el('name').textContent!==trial){missing.push([dev,trial,'name']);continue}
          if(trial.endsWith('_hold')){holds++;continue}
          const n=colors().future;
          if(n<8)missing.push([dev,trial,'future',n]);
          min=Math.min(min,n);
        }
      }
    }
    sz.height='';sz.width='';
    set('device',initial);
    return {count,holds,missing,min,errors:window.replayErrors}
    """)
    print(tag,result,flush=True)
    (out/(tag+'_checks.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2))
    assert not result['missing'] and not result['errors'],result

if __name__=='__main__':
    from replay import BUNDLES
    verify(Path(sys.argv[1]),Path(sys.argv[2]),
           sys.argv[3:] or list(BUNDLES))
