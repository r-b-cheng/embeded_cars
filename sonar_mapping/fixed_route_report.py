"""Figure-first report for the fixed-route paired benchmark.
Consumes actual artifacts; no hard-coded simulation results.
"""
import argparse,base64,csv,hashlib,io,json,math,pathlib,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon
ROOT=pathlib.Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'java'))
from hybrid_report import Book,png,INK,MUTED,TEAL,BLUE,GRAY,RED,BG
from experiment import SCENES,segments
from mapping import OCC,FREE
from reportlab.lib.colors import HexColor

GROUPS=['manual','stationary','active']
COLORS=[GRAY,BLUE,TEAL]
LABELS=['Manual','+ Stationary','+ Active']
ZH={'room':'空旷房间','box':'中心障碍物','L':'L 形场景','T':'T 形场景','slant':'斜墙与不规则障碍','staggered':'错位双墙'}
COL=ListedColormap(['#f8faf7','#b8c1c8','#e6bc71','#a83e35'])
POINTS=['#d99732','#16877d','#7652a1']

def read(p):
    with p.open(newline='',encoding='utf-8') as f:return list(csv.DictReader(f))
def select(rows,**kwargs):
    return [r for r in rows if all(str(r[k])==str(v) for k,v in kwargs.items())]
def avg(rows,k):
    return float(np.mean([float(r[k]) for r in rows])) if rows else float('nan')
def yes(rows,k):return sum(r[k]=='true' for r in rows)
def count(rows,k):return sum(int(r[k]) for r in rows)
def pairs(rows,a='manual',b='active',key='f1'):
    ids={}
    for r in rows:ids.setdefault(tuple(r[k] for k in ('scene','seed','profile','protocol')),{})[r['group']]=r
    return [(v[b],float(v[b][key])-float(v[a][key])) for v in ids.values() if a in v and b in v]
def boot(d):
    seeds=sorted({r['seed'] for r,x in d})
    means=[np.mean([x for r,x in d if r['seed']==s]) for s in seeds]
    rng=np.random.default_rng(1717)
    return np.quantile(rng.choice(means,(10000,len(means)),replace=True).mean(axis=1),[.025,.975])
def win(d):return sum(x>1e-9 for r,x in d),sum(abs(x)<=1e-9 for r,x in d),sum(x< -1e-9 for r,x in d)
def style(ax):ax.set_axisbelow(True);ax.grid(axis='y',alpha=.18);ax.spines[['top','right']].set_visible(False);ax.tick_params(labelsize=9)
def base(ax,scene):
    w,h=scene[1];ax.set(xlim=(-.13,w+.13),ylim=(-.13,h+.13),aspect='equal')
    ax.set_xticks([]);ax.set_yticks([]);ax.grid(False)
    for sp in ax.spines.values():sp.set_color('#c7d0d9')
def walls(ax,scene,dashed=False):
    if not dashed:
        for p in scene[2]:ax.add_patch(Polygon(p,facecolor='#dce3e7',edgecolor='none'))
    for e in segments(scene):ax.plot(*e.T,color='#243647',lw=.8 if dashed else 1.6,ls='--' if dashed else '-',alpha=.75 if dashed else 1)
def route_overlay(ax,route,color=BLUE,label=True):
    points=np.array(route['targets']);ax.plot(*points[:,:2].T,color=color,lw=1.4,zorder=3,alpha=.85)
    ax.scatter(*points[0,:2],marker='s',c='#22364b',s=19,zorder=7)
    for cp,c in zip(route['checkpoints'],POINTS):
        ax.scatter(cp['x'],cp['y'],c=c,s=45,edgecolors='white',linewidth=.6,zorder=8)
        if label:ax.annotate(str(cp['point']),(cp['x'],cp['y']),xytext=(5,5),textcoords='offset points',fontsize=9,weight='bold',color=c,zorder=10)
def route_panel(routes):
    fig,axs=plt.subplots(2,3,figsize=(11.2,6.1),layout='constrained')
    for ax,scene,route in zip(axs.flat,SCENES,routes):
        base(ax,scene);walls(ax,scene);route_overlay(ax,route)
        ax.set_title(f"{scene[0]}  |  {route['route_m']:.2f} m / {route['stops']} stops",fontsize=11)
    return png(fig)
def overview(rows):
    fig,axs=plt.subplots(2,2,figsize=(11.0,5.4),layout='constrained')
    cats=[('live3','nominal'),('live3','stress'),('legacy7','nominal'),('legacy7','stress')]
    xs=np.arange(4);bw=.24
    labels=['3-dir N','3-dir S','7-dir N','7-dir S']
    for ax,k,title,scale in zip(axs.flat,['f1','known','ghost','false_free'],['Wall F1','Known ROI (%)','Ghost occupied cells','False-free wall cells'],[1,100,1,1]):
        for i,g in enumerate(GROUPS):
            vals=[avg(select(rows,protocol=p,profile=n,group=g),k)*scale for p,n in cats]
            bars=ax.bar(xs+(i-1)*bw,vals,bw,color=COLORS[i],label=LABELS[i])
            ax.bar_label(bars,fmt='%.3f' if k=='f1' else '%.1f' if k=='known' else '%.0f',padding=2,fontsize=7)
        ax.set_xticks(xs,labels);ax.set_title(title,fontsize=11);style(ax)
        if k=='f1':ax.set_ylim(0,min(1.1,max(0.9,ax.get_ylim()[1]*1.15)));ax.legend(frameon=False,fontsize=8,ncol=3,loc='upper left')
    return png(fig)
def load(root,name,group,profile='nominal',protocol='live3'):
    return np.load(root/f'{name}-100-{profile}-{protocol}-{group}.npz')
def local_paths(ax,z,estimated=False):
    t=z['trace'];x='est_x' if estimated else 'true_x';y='est_y' if estimated else 'true_y'
    for i,c in enumerate(POINTS,1):
        mask=(t['phase']==1)&(t['checkpoint']==i)
        if mask.any():ax.plot(t[x][mask],t[y][mask],color=c,lw=1.5,zorder=5)
def scene_panel(root,scene,route):
    fig,axs=plt.subplots(1,4,figsize=(13.2,3.65),layout='constrained')
    ax=axs[0];base(ax,scene);walls(ax,scene);route_overlay(ax,route)
    active=load(root,scene[0],'active')
    ax.plot(*active['truth'][:,:2].T,color='#90a2b1',lw=.7,ls=':',zorder=2)
    local_paths(ax,active);ax.set_title('Fixed manual route\n+ actual local paths',fontsize=10)
    for i,g in enumerate(GROUPS):
        ax=axs[i+1];base(ax,scene)
        z=load(root,scene[0],g);o=z['origin'];p=z['prob'];s=z['seen']
        state=np.where((p<=FREE)&s,0,np.where(p>=OCC,3,np.where((p>.54)&s,2,1)))
        ax.imshow(state,origin='lower',extent=[o[0],o[0]+8,o[1],o[1]+8],vmin=0,vmax=3,cmap=COL,interpolation='nearest')
        walls(ax,scene,True);ax.plot(*z['track'][:,:2].T,color='#267d96',lw=1,alpha=.85)
        if g=='active':local_paths(ax,z,True)
        ax.set_title(LABELS[i]+'\nfinal map',fontsize=10)
    return png(fig)
def scene_bars(rows,scene):
    fig,ax=plt.subplots(figsize=(4.8,2.2),layout='constrained')
    x=np.arange(2);bw=.24
    for i,g in enumerate(GROUPS):
        vals=[avg(select(rows,scene=scene,protocol='live3',profile=p,group=g),'f1') for p in ('nominal','stress')]
        bars=ax.bar(x+(i-1)*bw,vals,bw,color=COLORS[i],label=LABELS[i])
        ax.bar_label(bars,fmt='%.3f',fontsize=8,padding=2)
    ax.set_xticks(x,['Nominal','Stress']);ax.set_ylim(0,1.1);ax.set_ylabel('Wall F1');style(ax);return png(fig)
def deltas_panel(rows):
    fig,axs=plt.subplots(1,2,figsize=(11.2,4.1),layout='constrained',sharey=True)
    for ax,protocol in zip(axs,('live3','legacy7')):
        rr=select(rows,protocol=protocol);d0=pairs(rr);d1=pairs(rr,'stationary')
        for y,scene in enumerate([s[0] for s in SCENES]):
            for ds,dy,col,label in [(d0,-.15,TEAL,'Active − manual'),(d1,.15,BLUE,'Active − stationary')]:
                vals=[v for r,v in ds if r['scene']==scene]
                ax.scatter(vals,[y+dy]*len(vals),s=13,alpha=.35,color=col)
                ax.scatter([np.mean(vals)],[y+dy],s=48,marker='D',color=col,label=label if y==0 else None,zorder=4)
        ax.axvline(0,color='#8a969f',ls='--',lw=1);ax.set_yticks(range(len(SCENES)),[s[0] for s in SCENES]);ax.set_xlabel('Paired difference in final wall F1')
        ax.set_title('3 bearings / live-like' if protocol=='live3' else '7 bearings / legacy')
        ax.legend(frameon=False,fontsize=9);ax.grid(axis='x',alpha=.15)
    return png(fig)
def return_panel(tasks,rows):
    fig,axs=plt.subplots(1,3,figsize=(12.4,3.7),layout='constrained')
    for profile,color in [('nominal',BLUE),('stress',TEAL)]:
        r=[x for x in select(tasks,protocol='live3',group='active',profile=profile) if x['started']=='true']
        axs[0].scatter([float(x['return_mm']) for x in r],[float(x['return_deg']) for x in r],s=18,color=color,alpha=.6,label=profile)
    axs[0].axvline(30,ls='--',color=RED);axs[0].axhline(3,ls='--',color=RED);axs[0].set(xlabel='True return error (mm)',ylabel='True yaw error (deg)',title='Local return accuracy');axs[0].legend(frameon=False,fontsize=8)
    cats=[s[0] for s in SCENES];x=np.arange(len(cats));bw=.36
    for i,g in enumerate(('stationary','active')):
        vals=[avg(select(rows,scene=s,protocol='live3',group=g),'extra_seconds') for s in cats]
        axs[1].bar(x+(i-.5)*bw,vals,bw,label=LABELS[i+1],color=COLORS[i+1])
    axs[1].set_xticks(x,cats,rotation=35,ha='right');axs[1].set(ylabel='Extra time per route (s)',title='Added time incl. rejoin');axs[1].legend(frameon=False,fontsize=8)
    for i,s in enumerate(cats):
        r=[x for x in select(tasks,scene=s,protocol='live3',group='active') if x['started']=='true']
        vals=[float(x['max_radius_m'])*100 for x in r]
        axs[2].scatter([i]*len(vals),vals,color=TEAL,alpha=.35,s=17)
        if vals:axs[2].scatter(i,np.mean(vals),color=INK,marker='D',s=32,zorder=5)
    axs[2].axhline(50,ls='--',color=RED);axs[2].set_xticks(x,cats,rotation=35,ha='right');axs[2].set(ylabel='True radius (cm)',title='Local motion radius')
    for ax in axs:style(ax)
    return png(fig)
def reference_panel(ref,rows):
    fig,ax=plt.subplots(figsize=(10.2,3.6),layout='constrained')
    xs=np.arange(len(SCENES));bw=.22
    for i,(data,label,color) in enumerate([(ref,'Exact original C (completed)',GRAY),(select(rows,protocol='legacy7',group='manual'),'New full-route manual, 7 beams',BLUE),(select(rows,protocol='legacy7',group='active'),'New full-route + active',TEAL)]):
        vals=[avg([r for r in data if r['scene']==scene[0] and r.get('completed','true').lower()=='true'],'f1') for scene in SCENES]
        rect=ax.bar(xs+(i-1)*bw,vals,bw,color=color,label=label);ax.bar_label(rect,fmt='%.3f',fontsize=8,padding=3)
    ax.set_xticks(xs,[s[0] for s in SCENES]);ax.set_ylim(0,1.04);ax.set_ylabel('Wall F1');ax.legend(frameon=False,ncol=3,fontsize=8,loc='upper left');style(ax)
    return png(fig)

def main():
    a=argparse.ArgumentParser();a.add_argument('root',type=pathlib.Path);a.add_argument('--commit',required=True);a.add_argument('--run',required=True);a.add_argument('--emit-base64',action='store_true');args=a.parse_args()
    root=args.root;rows=read(root/'metrics.csv');tasks=read(root/'tasks.csv');routes=json.loads((root/'routes.json').read_text());ref=read(root/'original_mode_c.csv')
    report=root/'fixed_route_algorithm_report.pdf';b=Book(report,'FIXED ROUTE RE-EVALUATION')
    b.header('完整固定人工路线：实验设计','直接读取 P0–P4 的 SCENES、route(scene)、segments(scene)；六张原始地图')
    b.image(route_panel(routes),36,125,770,367)
    b.para(36,107,'蓝线：原始人工路线，含每 20 cm 平移及每 30° 转向的停点；方块：起点；编号 1–3：按累计平移路程 25%、50%、75% 预先选定的补扫点。三组沿同一组几何停点执行完整路线，不能按结果挑选补扫点。',770,12,17)
    b.para(36,60,'人工跟踪几何停点采用物理真值模拟操作员；自主控制只接收估计位姿与回波。补扫结束若需人工回接，实际移动回路线，保留连续里程计。',770,11,15,TEAL)
    b.finish_page()
    b.header('整体地图效果：全路线三组对照','每种扫描协议：六场景 × 五种子 × 两噪声档，共 60 个三组配对；所有失败保留')
    b.image(overview(rows),35,117,772,373)
    b.para(36,99,'人工组完成全路线；原地组在相同节点旋转补扫，并尽量匹配自主组新增有效关键帧数量；自主组使用未修改的生产 V6 选点、移动、扫图、返程。N / S 为常规 / 压力噪声。',770,12,17)
    b.para(36,63,'全场景 ROI 与原实验一致，墙体容差 10 cm；F1 越高越好，误占据和墙体误判为空闲越少越好。原地匹配可能不足，按实际扫描数量和耗时另行报告。',770,11,15,MUTED)
    b.finish_page()
    for scene,route in zip(SCENES,routes):
        name=scene[0];r=select(rows,scene=name,protocol='live3')
        b.header(f'{ZH[name]}  /  {name}',f"原路线 {route['route_m']:.2f} m，{route['stops']} 个停点；代表试验：seed 100 / nominal / 3 方向")
        b.image(scene_panel(root,scene,route),33,242,776,254)
        b.image(scene_bars(r,name),36,73,359,158)
        tr=select(tasks,scene=name,protocol='live3',group='active',seed=100,profile='nominal')
        x=422;b.txt(x,221,'代表试验的三个补扫节点',14,TEAL)
        for i,cp in enumerate(route['checkpoints']):
            row=next((q for q in tr if int(q['checkpoint'])==cp['point']),None)
            label=f"{cp['point']}  ({cp['x']:.2f}, {cp['y']:.2f}) m"
            if row is None:desc='路线未到达'
            elif row['started']!='true':desc=f"未启动，净空 {float(row['clearance_m'])*100:.1f} cm"
            else:desc=f"新增 {row['extra_frames']} 帧；半径 {float(row['max_radius_m'])*100:.1f} cm；真值回位 {'达标' if row['true_return']=='true' else '未达标'}"
            b.txt(x,193-i*34,label,11,POINTS[i]);b.txt(x+3,177-i*34,desc,11)
        d=pairs(r);w,t,l=win(d)
        b.para(x,81,f"全部种子：自主相对纯人工平均 ΔF1 {np.mean([v for _,v in d]):+.3f}；改善/持平/下降 {w}/{t}/{l}。",380,11,14)
        b.txt(36,55,'红：占据；灰：未知；白：空闲；黄：弱占据；虚线：真实墙体；蓝：估计人工路线；彩线：各次局部探索。',10,MUTED)
        b.finish_page()
    b.header('逐次配对收益：是否真的值得移动？','每点为同场景、同种子、同噪声、同协议的一对最终地图差值；菱形为场景平均值')
    b.image(deltas_panel(rows),36,147,770,350)
    for i,protocol in enumerate(('live3','legacy7')):
        r=select(rows,protocol=protocol);da=pairs(r);ds=pairs(r,'stationary')
        ma=np.mean([v for _,v in da]);ms=np.mean([v for _,v in ds]);a0=win(da);a1=win(ds);ci=boot(da)
        b.para(36,126-i*37,f"{'三方向' if i==0 else '七方向'}：自主减人工 ΔF1 {ma:+.4f}（胜/平/负 {a0[0]}/{a0[1]}/{a0[2]}，种子聚类自助区间 [{ci[0]:+.3f}, {ci[1]:+.3f}]）；自主减原地 ΔF1 {ms:+.4f}（{a1[0]}/{a1[1]}/{a1[2]}）。",770,12,17)
    b.txt(36,51,'区间仅描述五个共享种子的实验波动；不能视为真实环境置信保证。',10,MUTED)
    b.finish_page()
    b.header('返程与代价：完整人工路线能否继续？','三方向协议；所有启动、跳过、回位误差与人工回接均记入任务表')
    b.image(return_panel(tasks,rows),36,180,770,300)
    r=select(rows,protocol='live3',group='active');tt=select(tasks,protocol='live3',group='active');started=[x for x in tt if x['started']=='true']
    manual=select(rows,protocol='live3',group='manual');sta=select(rows,protocol='live3',group='stationary')
    b.para(36,157,f"完整路线完成：人工 {yes(manual,'completed')}/{len(manual)}，原地 {yes(sta,'completed')}/{len(sta)}，自主 {yes(r,'completed')}/{len(r)}。自主启动 {len(started)}/{len(tt)}，真值 3 cm / 3° 回位 {yes(started,'true_return')}/{len(started)}，估计回位 {yes(started,'estimated_return')}/{len(started)}。未达标人工回接 {count(r,'assists')} 次，模拟接触 {count(r,'contacts')} 次。",770,12,18)
    b.para(36,107,f"每条路线平均新增有效帧：自主 {avg(r,'extra_frames'):.1f}、原地 {avg(sta,'extra_frames'):.1f}；平均额外耗时 {avg(r,'extra_seconds'):.1f} s / {avg(sta,'extra_seconds'):.1f} s。人工停点最大误差的平均值 {avg(r,'max_route_error_m')*100:.2f} cm；回接运动均保留里程计，无估计位姿重置。",770,12,18)
    b.finish_page()
    b.header('与 P0–P4 原报告的关系及结论','精确旧回放单独列出；新三组实验使用相同物理路线与新的连续闭环模型')
    b.image(reference_panel(ref,rows),36,236,770,260)
    refok=[x for x in ref if x['completed'].lower()=='true']
    b.para(36,212,f"精确重跑原 Python Mode C：{len(refok)}/{len(ref)} 条有效原始轨迹，平均 F1 {avg(refok,'f1'):.4f}。其余原轨迹碰撞保留原因。新闭环模型使用 Java 随机数及模拟人工停点反馈，七方向直接滤波入图，三方向实际走 HybridSonar 遥测收集逻辑。两类数值不可作为严格实现优劣的配对结论。",770,12,17)
    for i,protocol in enumerate(('live3','legacy7')):
        d=pairs(select(rows,protocol=protocol));ds=pairs(select(rows,protocol=protocol),'stationary')
        b.para(36,149-i*30,f"{'三方向' if i==0 else '七方向'}的完整路线：相对人工 ΔF1 {np.mean([v for _,v in d]):+.4f}，相对原地补扫 {np.mean([v for _,v in ds]):+.4f}。应结合逐场景收益、真实回位和耗时选择是否启动局部自主。",770,12,17,TEAL if i==0 else INK)
    b.para(36,79,'限制：二维近反射体声束、假定噪声和理想方向编码；未运行真实手机/MCU 闭环或真车。此次不改生产算法及 App 保护策略，仅修正验证口径。报告不再以两停点弱基线作为性能依据。',770,11,15,MUTED)
    b.finish_page();b.save()
    print('FIXED_REPORT',report.name,hashlib.sha256(report.read_bytes()).hexdigest(),report.stat().st_size,args.commit,args.run)
    if args.emit_base64:
        s=base64.b64encode(report.read_bytes()).decode()
        for i,start in enumerate(range(0,len(s),3000)):print('FIXED_PDF',i,s[start:start+3000])
        print('FIXED_PDF_END',len(s))
if __name__=='__main__':main()
