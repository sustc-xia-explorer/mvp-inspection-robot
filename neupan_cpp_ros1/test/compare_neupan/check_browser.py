#!/usr/bin/env python3
"""Render both local reports with a disposable headless Firefox profile."""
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


def verify(root, out):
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
            with opener.open(request, timeout=90) as res:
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
    with (out/'geckodriver.log').open('w') as log:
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
        req(sid+'/window/rect', {'width':1300, 'height':1020})
        req(sid+'/timeouts', {'script':80000})
        for tag in ['index', 'static32']:
            req(sid+'/url', {'url':(root/(tag+'.html')).resolve().as_uri()})
            time.sleep(.5)
            print(js('return document.title'), flush=True)
            shot('start')
            js('document.querySelector("#play").click()')
            time.sleep(1.3)
            advanced = js('document.querySelector("#play").click();return +document.querySelector("#clock").value')
            assert advanced > .1, advanced
            print('playback advanced', round(advanced, 2), flush=True)
            js('const el=document.querySelector("#clock");el.value=+el.max*.7;el.dispatchEvent(new Event("input"))')
            shot('seek')
            assert (out/(tag+'_start.png')).read_bytes() != (out/(tag+'_seek.png')).read_bytes()
            if tag == 'index':
                check_comparison(js)
            else:
                check_static(js, shot, root)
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


def check_comparison(js):
    result=js("""
    const invoke=(id,v)=>{let el=document.getElementById(id);el.value=v;el.dispatchEvent(new Event(id==='clock'?'input':'change'))};
    let n=0, smallest=Infinity;
    function test(id){
     const el=document.getElementById(id);
     const ctx=el.getContext('2d');
     const p=ctx.getImageData(0,0,el.width,el.height).data;let orange=0,teal=0;
     for(let j=0;j<p.length;j+=16){
      if(p[j]>p[j+1]+30&&p[j]>p[j+2]+75)orange++;
      if(p[j+1]>p[j]+40&&p[j+2]>p[j]+28)teal++;
     }
     if(!orange||!teal)throw new Error('No curves on '+id+' '+n+' '+[orange,teal]);
     smallest=Math.min(smallest,orange,teal)
    }
    for(let m of ['ipc','local']){
     invoke('device',m);
     for(let u of ['ideal','loop']){
      invoke('plant',u);
      for(let sc of [...document.querySelector('#scene').options]){
       invoke('scene',sc.value);
       for(let seed of [7,19,42]){
        invoke('seed',seed);
        for(let fraction of [0,.5,1]){
         invoke('clock',fraction*+document.getElementById('clock').max);
         test('map');test('speed');n++;
        }
       }
      }
     }
    }
    return [n,smallest]
    """)
    print('dynamic frames checked, min px',result,flush=True)
    assert result[0]==288
    js("document.querySelector('#clock').value=0;document.querySelector('#rate').value='.5';document.querySelector('#play').click();")
    time.sleep(1)
    v=js("document.querySelector('#play').click();return +document.querySelector('#clock').value")
    assert .18<v<.95,v
    print('half speed 1s',v)


def check_static(js, shot, root):
    times = {'local': {}, 'ipc': {}}
    with (root/'static32_audit.csv').open(encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            if row['version'] == 'f04':
                times[row['device']][row['case']] = {
                    key: float(row[key]) if row[key] else None
                    for key in ('stall_t','peak_t','jerk_t')}
    r=js('const logged='+json.dumps(times)+';'+"""
    let count=0,stalls=0,peak=0;
    const get=id=>document.getElementById(id);
    function choose(id,v){get(id).value=v;get(id).dispatchEvent(new Event(id==='clock'?'input':'change'))}
    function testCanvas(el){
     const c=get(el),pixels=c.getContext('2d').getImageData(0,0,c.width,c.height).data;let n=0;
     for(let i=0;i<pixels.length;i+=20)if(pixels[i+1]-pixels[i]>25&&pixels[i+2]-pixels[i]>25)n++;
     if(n<5)throw new Error(el+' has no trajectories or vehicles '+count+' '+get('scene').value)
    }
    for(let d of ['local','ipc']){
     choose('device',d);for(let op of [...get('scene').options]){
       choose('scene',op.value);
       if(get('caseId').innerText!==op.value)throw Error('selection failed')
       for(let f of [0,.45,1]){
         choose('clock',f*+get('clock').max);testCanvas('map');testCanvas('speed');count++
       }
       if(!get('stall').disabled){
        get('stall').click();if(Math.abs(+get('clock').value-logged[d][op.value].stall_t)>1e-4)throw Error('stall time'); if(!get('details').innerText.includes('已求解'))throw Error('stall jump failed');stalls++
       }
       if(!get('peak').disabled){get('peak').click();if(Math.abs(+get('clock').value-logged[d][op.value].peak_t-.1)>1e-4)throw Error('peak time');peak++}
       if(!get('jerk').disabled){get('jerk').click();if(Math.abs(+get('clock').value-logged[d][op.value].jerk_t-.1)>1e-4)throw Error('jerk time')}get('reset').click()
     }
    }
    return [count,stalls,peak]
    """)
    print('static frames, stalls and peaks',r,flush=True)
    assert r==[192,8,60]
    r=js("""const el=document.getElementById('filter');return ['stall','error','jerk','hold','old','all'].map(k=>{el.value=k;el.dispatchEvent(new Event('change'));return document.querySelectorAll('#matrix tbody tr').length})""")
    print('filters',r);assert r==[4,21,5,2,3,32]
    js("document.querySelector('#matrix tbody tr:nth-child(8) a').click();document.querySelector('#peak').click()");shot('corner','viewer')
    assert js("return document.getElementById('caseId').innerText")=='hard_90_walled'
    js("document.querySelector('#matrix tbody tr:nth-child(29) a').click();document.querySelector('#stall').click()");shot('stall','viewer')
    assert js("return document.getElementById('caseId').innerText")=='corridor_forward'


if __name__ == '__main__':
    verify(Path(sys.argv[1]), Path(sys.argv[2]))
