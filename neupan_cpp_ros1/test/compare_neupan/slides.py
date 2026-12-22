"""Editable 16:9 presentation. Uses the local LibreOffice UNO installation."""
import uno, subprocess, sys, os, json, time, math, tempfile
from pathlib import Path
from com.sun.star.beans import PropertyValue
from com.sun.star.awt import Point,Size
from com.sun.star.text.ControlCharacter import PARAGRAPH_BREAK
def prop(n,v):
    p=PropertyValue();p.Name=n;p.Value=v;return p
def pct(x):return f'{x:.2f}'
NAVY=0x142e49; DARK=0x12283e; WHITE=0xffffff; LIGHT=0xf0f5f7; BLUE=0x186fa1; TEAL=0x00786c; ORANGE=0xb55314; GREY=0x4d667b; BG=0xe0ecf0
class Deck:
    def __init__(self):
        self.tmp=tempfile.TemporaryDirectory()
        name='neupanreport'+str(os.getpid())
        self.proc=subprocess.Popen(['libreoffice','-env:UserInstallation='+Path(self.tmp.name).as_uri(),'--headless','--norestore','--nofirststartwizard','--accept=pipe,name='+name+';urp;StarOffice.ComponentContext'])
        ctx=uno.getComponentContext()
        resolver=ctx.ServiceManager.createInstanceWithContext('com.sun.star.bridge.UnoUrlResolver',ctx)
        for i in range(90):
            try:self.ctx=resolver.resolve('uno:pipe,name='+name+';urp;StarOffice.ComponentContext');break
            except Exception:time.sleep(.15)
        self.app=self.ctx.ServiceManager.createInstanceWithContext('com.sun.star.frame.Desktop',self.ctx)
        self.doc=self.app.loadComponentFromURL('private:factory/simpress','_blank',0,(prop('Hidden',True),))
        self.pages=self.doc.getDrawPages();self.i=0
    def close(self):
        self.doc.close(True);self.app.terminate();self.proc.wait(timeout=20);self.tmp.cleanup()
    def obj(self,typ,x,y,w,h):
        s=self.doc.createInstance('com.sun.star.drawing.'+typ+'Shape')
        self.page.add(s);s.setPosition(Point(round(x*1000),round(y*1000)));s.setSize(Size(max(1,round(w*1000)),max(1,round(h*1000))))
        s.LineStyle=uno.Enum('com.sun.star.drawing.LineStyle','NONE')
        return s
    def rect(self,x,y,w,h,color):
        s=self.obj('Rectangle',x,y,w,h);s.FillStyle=uno.Enum('com.sun.star.drawing.FillStyle','SOLID');s.FillColor=color
    def text(self,x,y,w,h,t,pt=16,col=NAVY,b=False):
        s=self.obj('Text',x,y,w,h)
        s.FillStyle=uno.Enum('com.sun.star.drawing.FillStyle','NONE')
        s.TextAutoGrowHeight=False;s.TextAutoGrowWidth=False
        s.TextLeftDistance=s.TextRightDistance=s.TextUpperDistance=s.TextLowerDistance=0
        s.TextVerticalAdjust=uno.Enum('com.sun.star.drawing.TextVerticalAdjust','CENTER')
        s.setString(str(t));c=s.createTextCursor();c.gotoEnd(True)
        c.CharFontName='Liberation Sans';c.CharFontNameAsian='Noto Sans CJK SC';c.CharHeight=pt;c.CharHeightAsian=pt;c.CharColor=col
        c.CharWeight=c.CharWeightAsian=150. if b else 100.
        return s
    def slide(self,name,headline,subtitle):
        self.page=self.pages.getByIndex(0) if self.i==0 else self.pages.insertNewByIndex(self.i)
        while self.page.getCount():self.page.remove(self.page.getByIndex(0))
        self.i+=1
        self.page.Width=33867;self.page.Height=19050
        self.rect(0,0,33.87,19.05,WHITE)
        self.rect(0,0,.24,19.05,TEAL)
        self.text(1.35,.55,28,.72,'NEUPAN     /     FW-MINI     +     V11 F04                  '+name,12,TEAL,True)
        self.text(30.9,.48,2,.8,f'{self.i:02}',14,GREY,True)
        self.text(1.32,1.52,31.5,1.44,headline,28,NAVY,True)
        self.text(1.38,3.05,31.3,.99,subtitle,14,GREY)
        self.rect(1.38,17.73,31,.032,BG)
        self.text(1.38,17.85,31,.67,'2026.12.21    /    CPU 单线程    ·    相同 FW-mini 权重    ·    15 步 × 0.15 秒    ·    仿真数据    /    详见随附 CSV 与逐帧回放',10,GREY)
    def note(self,y,title,txt,warning=False):
        color=ORANGE if warning else TEAL
        self.rect(1.4,y,31.,1.92,LIGHT);self.rect(1.4,y,.11,1.92,color)
        self.text(1.91,y+.06,4.35,1.8,title,15,color,True);self.text(6.04,y+.03,25.7,1.85,txt,13.3,NAVY)
    def tile(self,x,y,w,tag,v,txt,col=TEAL):
        self.rect(x,y,w,3.5,LIGHT);self.text(x+.43,y+.22,w-.66,.67,tag,12,GREY)
        self.text(x+.43,y+.91,w-.56,1.4,v,26,col,True);self.text(x+.43,y+2.47,w-.68,.75,txt,11,GREY)
    def table(self,y,widths,headers,rows,lh=1.28,pt=15):
        for j,row in enumerate([headers]+rows):
            x=1.4;top=y+j*lh
            self.rect(x,top,sum(widths),lh-.03,NAVY if not j else LIGHT if j%2 else 0xf9fbfc)
            for k,(width,t) in enumerate(zip(widths,row)):
                col=WHITE if j==0 else (TEAL if 'F04' in str(row[0]) else NAVY)
                self.text(x+.3,top,width-.35,lh-.03,t,pt if j else pt-1,col,j==0 or k==0)
                x+=width
    def export(self,root):
        for ext,fmt in [('pptx','Impress MS PowerPoint 2007 XML'),('pdf','impress_pdf_Export')]:
            self.doc.storeToURL((root/('report.'+ext)).as_uri(),(prop('FilterName',fmt),prop('Overwrite',True)))
def trajectory(deck,root,traces,name,x):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.patches import Circle
    data=traces['ipc'][name];sc=data['scene']
    img=root/(name+'.png')
    fig,ax=plt.subplots(figsize=(7.1,3.6),dpi=155)
    for a,b,c,d in sc['walls']:ax.plot([a,c],[b,d],lw=3,color='#899bad')
    for a,b,r in sc['fixed']:ax.add_patch(Circle((a,b),r,color='#697d8b'))
    if sc['motion']:
        _,u,v=zip(*sc['motion']);ax.plot(u,v,color='#a468ca',lw=2,ls='-.')
        ax.scatter(u,v,color='#b698ca',s=20)
    ax.plot(*zip(*sc['path']),ls='--',lw=1.5,color='#728193')
    for m,c in [('py','#bf571f'),('f04','#007970')]:
        a=data['loop'+m]['t']
        ax.plot([j[1] for j in a],[j[2] for j in a],lw=2.7,color=c)
        ax.scatter(a[-1][1],a[-1][2],s=26,color=c)
    ax.set_aspect('equal',adjustable='box');ax.grid(color='#e1eaf1',lw=.7);ax.set_axisbelow(True)
    ax.tick_params(colors='#526779',labelsize=9);ax.set_xlim(-3.5,3.5)
    if name.startswith('bend'):ax.set_ylim(-1.15,3.45);ax.set_xlim(-3.4,2.6)
    else:ax.set_ylim(-1.6,1.6)
    for s in ax.spines.values():s.set_visible(False)
    fig.tight_layout(pad=.5);fig.savefig(img);plt.close(fig)
    provider=deck.ctx.ServiceManager.createInstanceWithContext('com.sun.star.graphic.GraphicProvider',deck.ctx)
    shape=deck.obj('GraphicObject',x,5.3,14.9,7.55)
    shape.Graphic=provider.queryGraphic((prop('URL',img.as_uri()),))
def draw(deck,root,s):
    d=deck
    ts=lambda device,mode:s[device]['timing'][mode]
    tm=lambda device,mode,k='frame_ms':ts(device,mode)[k]['mean']
    def ratio(device,key='frame_ms'):return tm(device,'py',key)/tm(device,'f04',key)
    a=s['ipc'];b=s['local'];p=ts('ipc','py');f=ts('ipc','f04')
    d.slide('双平台性能验证','NeuPAN 在工控机上的规划速度与轨迹精度','本机 i7-13620H 与工控机 i5-1135G7　 /　 每台 24 段相同输入，共 1,440 个正式计时帧')
    for i,(tag,label,txt) in enumerate([('工控机整帧加速',f"{ratio('ipc'):.2f}×",'相对原版 Python'),('工控机 F04 整帧均值',f"{tm('ipc','f04'):.2f} ms",f"原版 {tm('ipc','py'):.2f} ms"),('F04 帧耗时 P99',f"{f['frame_ms']['p99']:.2f} ms",f"超过 100 ms 的有 {f['frame_ms']['over100']} 帧")]):
        d.tile(1.4+10.55*i,4.7,9.91,tag,label,txt)
    for i,(key,label) in enumerate([('dune_ms','DUNE 距离估计'),('nrmp_ms','NRMP 优化'),('frame_ms','整帧计算')]):
        y=8.95+i*1.84;z=17.2/tm('ipc','py')
        d.text(1.4,y,5.7,1.4,label,16,NAVY,True)
        for j,(m,col) in enumerate([('py',0xd49c74),('f04',TEAL)]):
            n=tm('ipc',m,key);yy=y+j*.67
            d.rect(7,yy, max(.02,z*n),.46,col);d.text(7.23+z*n,yy-.19,3.65,.82,f'{n:.2f} ms',12,col,True)
        d.text(28.2,y-.02,4,1.3,f'{ratio("ipc",key):.2f}×',19,TEAL,True)
    d.note(15.25,'读图说明','橙色为原版 Python，绿色为当前 C++ F04。时间越短越好。加速比按两者的帧均值相除，不能换算成车辆行驶速度。')
    for device,title in [('local','本机'),('ipc','工控机')]:
        t=s[device]['timing']
        d.slide('分段计时    /    '+title,title+'上每个规划周期的时间分布',s[device]['cpu']+'　 /　 每帧累计全部 PAN 迭代，单位 ms')
        rows=[]
        for code,label in [('py','Python 原版'),('cpp','C++ 同模型'),('fast','同模型 + FTZ'),('f04','F04 四轮转向')]:
            r=t[code];u=r['frame_ms']
            rows.append([label]+[pct(r[k]['mean']) for k in ('flow_ms','dune_ms','nrmp_ms','other_ms','frame_ms')]+[pct(u['p95']),pct(u['p99']),pct(u['max']),u['over100']])
        d.table(4.62,[5.1,2.5,3.,3.,2.45,2.9,2.65,2.85,3.25,3.3],['实现','点流','DUNE','NRMP','其余','整帧','P95','P99','最大','超时帧'],rows,1.43,14)
        d.note(12.5,'平均耗时',f"F04 的 DUNE、NRMP、整帧相对原版分别加速 {ratio(device,'dune_ms'):.2f}×、{ratio(device,'nrmp_ms'):.2f}×、{ratio(device):.2f}×。超过 100 ms 记一次超时。")
        u=s[device]['active']
        d.note(14.95,'复核',f"限定四种实现都调用优化器的 {u['py']['frame_ms']['n']} 帧，整帧加速比为 {u['py']['frame_ms']['mean']/u['f04']['frame_ms']['mean']:.2f}×。不含传感器采样、ROS 调度、消息传输与执行机构延迟。")
    d.slide('实现分析','哪些变化带来了计算提速','原版与同模型移植使用相同的差速运动学、参考速度、规划时域、DUNE 权重和主要代价参数')
    rows=[]
    for dev,title in [('local','本机'),('ipc','工控机')]:
        x,y,z=(ts(dev,k) for k in ['py','cpp','fast'])
        rows.append([title]+[pct(k['dune_ms']['mean']) for k in (x,y,z)]+[f"{y['dune_ms']['mean']/z['dune_ms']['mean']:.2f}×",pct(x['nrmp_ms']['mean']),pct(y['nrmp_ms']['mean'])])
    d.table(4.6,[3.4,4.3,4.7,4.5,4.1,4.9,5.1],['设备','原版 DUNE','移植 DUNE','开启 FTZ','FTZ 收益','原版 NRMP','移植 NRMP'],rows,1.4,14)
    d.note(9.62,'DUNE','C++ 同模型的两次运行只切换 flush_denormals。对极小浮点数作归零处理后，网络计算耗时下降。表中耗时单位为 ms。')
    d.note(12.08,'NRMP','原版通过 CVXPYLayers 与 ECOS 求解。C++ 使用 OSQP，复用稀疏矩阵结构并更新系数。F04 还压缩了部分冗余约束。')
    d.note(14.55,'F04 特点','优化时考虑轮速与转角可行性、前方弯道和速度变化代价。用连续扫描估算障碍运动，预测中加入到达时间的不确定性。')
    d.slide('数值精度','同一输入下，规划输出相差多少','用差速模型隔离四轮转向改动。比较首个控制指令，并对可配对的 15 步预测轨迹计算位置误差。')
    rows=[]
    for dev,label in [('local','本机'),('ipc','工控机')]:
        x=s[dev]['accuracy']
        rows.append([label,f"{x['v_abs']['mean']*1000:.3f}",f"{x['w_abs']['mean']*1000:.3f}",f"{x['horizon_rms_cm']['mean']:.4f}",f"{x['horizon_rms_cm']['n']}",round(x['stop_diff']['mean']*1440)])
    d.table(4.68,[3.4,5.9,6.45,6.3,4.2,4.75],['设备','速度 MAE mm/s','角速度 MAE mrad/s','预测 RMS 均值 cm','配对帧数','停车分歧帧'],rows,1.55,14)
    d.note(10.1,'网络核验','1,000 个固定点对照 .pth 与 .bin 网络输出。两台机器的最大绝对误差均低于 0.00002。该量是神经网络输出差，不是车身距离误差。')
    d.note(12.53,'误差口径','指令 MAE 是 1,440 帧绝对差的平均值。每帧预测位置 RMS 在未来 15 个时刻计算，再跨帧平均。求解器和数值容差不同。')
    d.note(14.96,'解释范围','这些数值衡量复现原版的程度。F04 已更换运动学和目标约束，其运行精度通过下一页的实走轨迹和停车位置衡量。')
    d.slide('工控机    /    闭环实验','相同底盘下的行驶速度和跟踪误差','每种底盘各测 8 类场景 × 3 个种子。激光随各自位姿生成，两套规划器都看不到行人真值。')
    rows=[]
    for k,name in [('ideal','理想'),('loop','四轮转向')]:
        for m,model in [('py','原版'),('f04','F04')]:
            g=a[k][m];u=g['all']
            rows.append([name+' · '+model,u['raw_arrivals'],str(u['arrivals'])+'/24',u['collisions'],f"{u['mean_v']:.3f}",pct(g['static']['rmse_cm']),pct(u['min_gap']*100),u['limited']])
    d.table(4.57,[5.6,3.1,3.45,2.1,4.,4.8,4.5,3.4],['底盘 · 实现','报到达','停稳到达','碰撞','均速 m/s','静态误差 cm','净距 cm','限幅帧'],rows,1.3,14)
    d.note(11.75,'停稳条件','规划器已报到达，速度低于 0.01 m/s，角速度低于 0.02 rad/s，车身中心距目标不超过 10 cm，且全程没有碰撞。')
    d.note(14.2,'统计范围','均速包含停车。静态误差取 12 次静态穿行的逐场横向 RMSE 均值，未完成的轨迹仅覆盖已行驶段。净距为所有场次的最小值。',True)
    tr=json.loads((root/'trajectories.json').read_text())
    d.slide('工控机    /    轨迹实测','带墙转角与横穿时，两辆虚拟车如何行驶','橙线为原版，绿线为 F04，灰虚线为给定路线，紫线为行人路径。单位 m，固定种子 7，采用四轮转向底盘。')
    for i,(k,title) in enumerate([('bend_7','带墙转角'),('crossing_7','横穿')]):
        x=1.45+16*i;data=tr['ipc'][k];trajectory(d,root,tr,k,x)
        d.text(x+.2,4.25,14.7,1.,title,18,NAVY,True)
        for j,(m,title,color) in enumerate([('looppy','原版',ORANGE),('loopf04','F04',TEAL)]):
            g=data[m]['s'];status=dict(outside='超出停车容差',collision='碰撞',timeout='超时',arrived='停稳到达',stopped='停滞')[g['status']]
            d.text(x+.27,12.9+j*.86,14.6,.83,f"{title}　{status}　{g['seconds']:.1f} s　最小净距 {100*g['min_gap']:.1f} cm",13.2,color,True)
    d.note(15.25,'回放','打开 index.html 可切换设备、底盘、场景和种子。拖动进度条可以同时查看两条速度曲线与当前帧的 DUNE、NRMP、整帧时间。')
    d.slide('适用边界','原静态 32 组暴露出的不足','使用旧版固定地图与原验收阈值。每组 30 条导航和 2 条保护停车，测试对象为 V7 与 F04 两套 C++ 配置。')
    rows=[]
    for dev,name in [('local','本机'),('ipc','工控机')]:
        for code in ('v7','f04'):
            x=s[dev]['static'][code]
            rows.append([name+' · '+code.upper(),f"{x['arrived']}/30",f"{x['holds']}/2",x['collision'],x['cte_fail'],x['jerk_fail'],f"{x['strict']}/32"])
    d.table(4.56,[5.65,3.9,3.85,2.6,5.2,5.3,4.5],['设备 · 版本','导航到达','保护停车','碰撞','偏差 >10 cm','jerk 超限','完整通过'],rows,1.3,14)
    d.note(11.73,'已发现','工控机 F04 未到达场景为 '+('、'.join(a['static']['f04']['failed']) or '无')+'。偏差与 jerk 可能在同一场景中同时超限。',True)
    d.note(14.17,'下一步','优先分析连续零速和大幅转向时的可行性，再检验高速制动与转向响应。当前结果仅适用于仿真，实车启动默认参数保持不变。',True)
    d.export(root)
if __name__=='__main__':
    root=Path(sys.argv[1]).resolve()
    d=Deck()
    try:draw(d,root,json.loads((root/'stats.json').read_text()))
    finally:d.close()
