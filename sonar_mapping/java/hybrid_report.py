"""Render evidence directly from host-test outputs, never from hand-entered results.
Run after HybridSonarTest, HybridAblation, and hybrid_protocol.py.
"""
import argparse, base64, csv, hashlib, io, json, math, statistics
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.lines import Line2D
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.colors import HexColor
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

FONT = "WenQuanYi"
font_path = Path("/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc")
if not font_path.exists():
    raise RuntimeError("Install fonts-wqy-zenhei to embed Chinese glyphs in the PDFs")
pdfmetrics.registerFont(TTFont(FONT, str(font_path), subfontIndex=0))
W,H = landscape(A4)
INK="#203044"; MUTED="#53687A"; TEAL="#16877D"; BLUE="#4776A7"; GRAY="#A2AEB8"; RED="#BE6151"; BG="#F3F6F8"
NAMES=["room","corner","corridor","staggered","oblique"]
ZH=["空旷房间","直角墙角","狭窄走廊","错位双墙","斜向障碍物"]
ROOM=[[-1.2,-1.1,1.4,-1.1],[1.4,-1.1,1.4,1.2],[1.4,1.2,-1.2,1.2],[-1.2,1.2,-1.2,-1.1]]
WALLS=[ROOM,[[-.65,-.65,1.6,-.65],[-.65,-.65,-.65,1.6],[1.6,-.65,1.6,1.6],[1.6,1.6,-.65,1.6]],
       [[-1.8,-.55,1.8,-.55],[-1.8,.55,1.8,.55],[-1.8,-.55,-1.8,.55],[1.8,-.55,1.8,.55]],
       ROOM+[[.75,-1.1,.75,.18],[1.05,.05,1.05,1.2]],
       ROOM+[[.62,.38,1.15,.75],[1.15,.75,1.32,.52],[1.32,.52,.79,.15],[.79,.15,.62,.38]]]
plt.rcParams.update({"font.size":10,"axes.spines.top":False,"axes.spines.right":False,
                    "axes.labelcolor":INK,"axes.edgecolor":"#B5C0C8","text.color":INK,
                    "figure.facecolor":"white","axes.facecolor":"white","axes.grid":True,"grid.alpha":.18})
def read(path):
    with path.open(encoding="utf-8") as f:return list(csv.DictReader(f))
def mean(rows,key):return statistics.mean(float(x[key]) for x in rows)
def maxval(rows,key):return max(float(x[key]) for x in rows)
def passed(x):return float(x["return_mm"])<=30 and float(x["return_deg"])<=3
def success(rows):return sum(passed(x) for x in rows)
def groups(rows,profile):return [x for x in rows if x["profile"]==profile]
def style(ax):
    ax.set_axisbelow(True);ax.tick_params(labelsize=9)
def png(fig):
    b=io.BytesIO();fig.savefig(b,format="png",dpi=135,facecolor="white",bbox_inches="tight",pad_inches=.12);plt.close(fig);b.seek(0);return b
class Book:
    def __init__(self,path,kicker):
        self.c=canvas.Canvas(str(path),pagesize=(W,H),pageCompression=1)
        self.c.setTitle(kicker);self.kicker=kicker;self.n=0
    def txt(self,x,y,text,size=12,color=INK,font=FONT):
        self.c.setFillColor(HexColor(color));self.c.setFont(font,size);self.c.drawString(x,y,str(text))
    def para(self,x,y,text,width=760,size=13,leading=19,color=INK,font=FONT):
        for part in str(text).split("\n"):
            line=""
            for ch in part:
                if pdfmetrics.stringWidth(line+ch,font,size)>width and line:
                    self.txt(x,y,line,size,color,font);y-=leading;line=ch
                else:line+=ch
            if line:self.txt(x,y,line,size,color,font);y-=leading
        return y
    def header(self,title,subtitle=""):
        self.n+=1
        self.c.setFillColor(HexColor(TEAL));self.c.rect(0,H-6,W,6,fill=1,stroke=0)
        self.txt(36,H-31,"EMBEDDED CARS   /   "+self.kicker,10,MUTED,"Helvetica")
        self.txt(36,H-66,title,25)
        self.txt(36,H-89,subtitle,12,MUTED)
    def image(self,img,x,y,w,h):
        reader=ImageReader(img);iw,ih=reader.getSize();scale=min(w/iw,h/ih)
        self.c.drawImage(reader,x+(w-iw*scale)/2,y+(h-ih*scale)/2,iw*scale,ih*scale,mask="auto")
    def card(self,x,y,w,h,label,value,sub=""):
        self.c.setFillColor(HexColor(BG));self.c.roundRect(x,y,w,h,8,fill=1,stroke=0)
        self.txt(x+13,y+h-18,label,11,MUTED);self.txt(x+13,y+h-47,value,22,TEAL,"Helvetica-Bold")
        if sub:self.txt(x+13,y+9,sub,9,MUTED)
    def code(self,x,y,width,lines):
        h=20+15*len(lines);self.c.setFillColor(HexColor(BG));self.c.roundRect(x,y-h,width,h,6,fill=1,stroke=0)
        for i,line in enumerate(lines):self.txt(x+12,y-18-i*15,line,10,INK,"Courier")
        return y-h
    def finish_page(self):
        self.c.setStrokeColor(HexColor("#D4DCE3"));self.c.line(36,35,W-36,35)
        self.txt(36,18,"dev/manual-active-sonar-mapping  |  Java Mode C + K protocol",9,MUTED,"Helvetica")
        self.c.setFont("Helvetica",9);self.c.drawRightString(W-36,18,str(self.n).zfill(2))
        self.c.showPage()
    def save(self):self.c.save()

def summary_plot(rows):
    fig,ax=plt.subplots(figsize=(7,4.6))
    x=np.arange(2);bw=.23
    for i,(k,label,color) in enumerate([("manual_f1","Manual prefix",GRAY),("stationary_f1","Stationary, matched scans",BLUE),("hybrid_f1","Manual + active",TEAL)]):
        vals=[mean(groups(rows,p),k) for p in ("nominal","stress")]
        rect=ax.bar(x+(i-1)*bw,vals,bw,label=label,color=color)
        ax.bar_label(rect,fmt="%.3f",fontsize=9,padding=4)
    ax.set_xticks(x,["Nominal","Stress"]);ax.set_ylim(0,.82);ax.set_ylabel("Wall F1 (10 cm tolerance)")
    ax.legend(loc="upper left",fontsize=9,frameon=False);style(ax);return png(fig)

def load_grid(path):
    with path.open() as f:origin=np.array([float(x) for x in f.readline().split(",")]);p=np.loadtxt(f,delimiter=",")
    return origin,p
def scene_plot(root,index):
    name=NAMES[index];fig,axs=plt.subplots(1,3,figsize=(12.6,4.15),layout="constrained")
    tr=np.genfromtxt(root/(name+"-trace.csv"),delimiter=",",names=True)
    cmap=ListedColormap(["#F8FAF7","#B0B8C0","#E8C889","#B64236"])
    for i,ax in enumerate(axs):
        if i>0:
            org,p=load_grid(root/(name+("-manual.csv" if i==1 else "-hybrid.csv")))
            state=np.where(p<=.35,0,np.where(p>=.65,3,np.where(p>.5,2,1)))
            ax.imshow(state,origin="lower",extent=[org[0],org[0]+8,org[1],org[1]+8],cmap=cmap,vmin=0,vmax=3,interpolation="nearest")
        for x,y,a,b in WALLS[index]:ax.plot([x,a],[y,b],color=INK,lw=2 if i==0 else .8,ls="-" if i==0 else "--",alpha=1 if i==0 else .8)
        ax.plot([-.25,0],[0,0],color=BLUE,lw=1.6,ls="--");ax.scatter([0],[0],s=20,color=BLUE,zorder=8)
        if i==2 and np.size(tr):
            ax.plot(tr["true_x"],tr["true_y"],color=TEAL,lw=1.8)
            ax.plot(tr["est_x"],tr["est_y"],color=BLUE,lw=.9,ls=":")
            zoom=ax.inset_axes([.56,.04,.42,.40])
            zoom.plot(tr["true_x"],tr["true_y"],color=TEAL,lw=1.5);zoom.plot(tr["est_x"],tr["est_y"],color=BLUE,lw=1,ls=":")
            zoom.scatter([0],[0],s=12,color=BLUE);zoom.set_xlim(-.33,.33);zoom.set_ylim(-.33,.33);zoom.set_aspect("equal");zoom.tick_params(labelsize=6);zoom.set_title("Trajectory zoom",fontsize=7)
        ax.set(xlim=(-1.85,1.85),ylim=(-1.85,1.85),aspect="equal",xlabel="x (m)",ylabel="y (m)" if i==0 else "")
        ax.set_title(["True geometry","Manual prefix","Manual + local active"][i],fontsize=12)
        ax.grid(False);ax.tick_params(labelsize=8)
    return png(fig)

def ablation_plot(rows):
    fig,axs=plt.subplots(2,2,figsize=(10.8,5.1),layout="constrained")
    variants=sorted({int(x["variant"]) for x in rows})
    for profile,color in [("nominal",BLUE),("stress",TEAL)]:
        rr=[[x for x in rows if int(x["variant"])==v and x["profile"]==profile] for v in variants]
        for ax,vals,ylabel in [(axs[0,0],[mean(r,"hybrid_f1") for r in rr],"Wall F1"),
                               (axs[0,1],[100*success(r)/len(r) for r in rr],"True return pass (%)"),
                               (axs[1,0],[mean(r,"max_radius_mm")/10 for r in rr],"Mean max radius (cm)"),
                               (axs[1,1],[mean(r,"seconds") for r in rr],"Mean mission (s)")]:
            ax.plot(variants,vals,"o-",color=color,label=profile.title(),lw=1.7,ms=5);ax.set_xticks(variants,[f"V{v}" for v in variants]);ax.set_ylabel(ylabel);style(ax)
    axs[0,0].legend(frameon=False,fontsize=8);axs[0,1].set_ylim(0,110);return png(fig)

def returns_plot(rows,proto):
    fig,axs=plt.subplots(1,2,figsize=(11.4,4.2),layout="constrained")
    ax=axs[0]
    for profile,color in [("nominal",BLUE),("stress",TEAL)]:
        r=groups(rows,profile);ax.scatter([float(x["return_mm"]) for x in r],[float(x["return_deg"]) for x in r],label=profile.title(),color=color,s=28,alpha=.75)
    ax.axvline(30,ls="--",color=RED);ax.axhline(3,ls="--",color=RED);ax.set(xlabel="True return position error (mm)",ylabel="True yaw error (deg)",title="Independent kinematic trials");ax.legend(frameon=False)
    ax=axs[1];xs=np.arange(len(proto));errors=[math.hypot(x["true_x_mm"],x["true_y_mm"]) for x in proto]
    rect=ax.bar(xs,errors,color=[TEAL if e<=30 else RED for e in errors]);ax.bar_label(rect,fmt="%.1f",fontsize=9,padding=3)
    ax.axhline(30,ls="--",color=RED);ax.set_xticks(xs,[x["scene"] for x in proto],rotation=22,ha="right");ax.set(ylabel="True return position error (mm)",title="Production C protocol loop")
    for a in axs:style(a)
    return png(fig)

def algorithm(root,proto,variant,commit,out):
    rows=read(root/"metrics.csv");r=[x for x in rows if x["profile"]!="noecho"];no=[x for x in rows if x["profile"]=="noecho"][0]
    ab=read(root/"ablation.csv");b=Book(out,"HYBRID MAPPING VALIDATION")
    b.header("人工移动 + 局部自主补图：实验结果",f"策略 V{variant}  |  生产 Java 控制器  |  五场景、两噪声档、独立种子 300–304")
    b.image(summary_plot(r),35,116,540,370)
    b.card(590,395,216,80,"任务终止",f"{len(rows)}/{len(rows)}","含无回波专项")
    b.card(590,305,216,80,"真实回位达标",f"{success(r)}/{len(r)}","3 cm + 3°；仿真真值")
    b.card(590,215,216,80,"模拟接触次数",str(sum(int(x["contacts"]) for x in rows)),"模型内观察值")
    b.card(590,125,216,80,"最大实际平移半径",f"{maxval(r,'max_radius_mm')/10:.1f} cm","50 cm 是范围上限")
    b.para(36,98,"F1 比较的是墙体匹配质量（10 cm 容差、起点 1.8 m ROI）。原地对照匹配新增有效关键帧数量；人工前缀相同。主动补图收益不能解释为真实环境保证。",770,12,17)
    b.finish_page()
    for i,name in enumerate(NAMES):
        q=next(x for x in r if x["scene"]==name and x["seed"]=="300" and x["profile"]=="nominal")
        b.header(f"场景 {i+1:02d}  /  {ZH[i]}","实际输出概率栅格 · 同一人工前缀 · nominal / seed 300")
        b.image(scene_plot(root,i),35,155,772,335)
        b.card(36,77,175,65,"人工 F1",f"{float(q['manual_f1']):.3f}")
        b.card(226,77,175,65,"原地 F1",f"{float(q['stationary_f1']):.3f}")
        b.card(416,77,175,65,"混合 F1",f"{float(q['hybrid_f1']):.3f}")
        b.card(606,77,200,65,"最大实际半径",f"{float(q['max_radius_mm'])/10:.1f} cm")
        b.txt(36,55,"深红＝占据；白＝空闲；灰＝未知；黄＝弱占据。虚线墙仅作评价参考；绿线真值、蓝点线估计轨迹。",11,MUTED)
        b.finish_page()
    b.header("七组策略：基线与六轮改进","开发种子 200–202，五场景 × 两噪声档；V6 从 V1 分支，不继承 V2–V5")
    b.image(ablation_plot(ab),34,170,770,330)
    descriptions=[("V0","基线：10 cm 候选格、直观信息增益、最短角度返程"),("V1","返程追踪未绕回航向，减少完整旋转带来的陀螺仪比例误差"),
                  ("V2","全部转向约束至任务初始航向的角度代表值"),("V3","对扫描顺序穷举，降低总转角"),
                  ("V4","细化到 5 cm 候选格，奖励空间新颖性"),("V5","用每个实际车身航向与声束位置估计信息收益"),
                  ("V6","V1 + 15 mm 返程位置目标，恢复朝向后复核位移")]
    for i,(tag,desc) in enumerate(descriptions):b.txt(37+(i//4)*390,151-(i%4)*21,f"{tag}  {desc}",11,TEAL if int(tag[1:])==variant else INK)
    b.txt(36,58,f"默认交付 V{variant}；以开发对照与独立测试区分模型内表现。回位阈值同时考虑位置和角度。",11,MUTED)
    b.finish_page()
    b.header("回位误差与控制协议联动","真实位姿只用于评分；设备运行时仅依赖 MCU 融合里程计")
    b.image(returns_plot(r,proto),35,148,772,345)
    pr=sum(math.hypot(x["true_x_mm"],x["true_y_mm"])<=30 and abs(x["true_heading_deg"])<=3 for x in proto)
    b.para(36,123,f"五场景实际 Java / C 控制协议：{sum(x['estimated_returned'] for x in proto)}/5 估计回位，{pr}/5 真实回位达标，模拟接触 {sum(x['contacts'] for x in proto)} 次。实际半径 {min(x['max_radius_mm'] for x in proto)/10:.1f}–{max(x['max_radius_mm'] for x in proto)/10:.1f} cm。房间和走廊等模型中的表现需现场重新确认。",770,12,18)
    b.para(36,75,f"全无回波专项：新增关键帧 {int(no['hybrid_frames'])-int(no['manual_frames'])}，耗时 {float(no['seconds']):.1f} s，仍完成有界任务；不把无回波写成空闲，也不因单次超时退出。",770,12,18,TEAL)
    b.finish_page()
    b.header("结论与工程边界","源码提交 "+commit[:12]+"  |  Java 8 编译、原导航回归、实际 C 控制协议与 Android APK 构建另见 CI")
    b.para(36,476,"1. 统一建图：人工停车和自主停车使用相同的 Mode C 概率更新。直接消费 MCU 的 x/y/航向；不重复积分陀螺仪，也不将估计回位作为真实闭环锚点。",745,16,24)
    b.para(36,399,"2. 质量与探索：与匹配关键帧数量的原地扫描对照一起报告。安全可达路径使用 5 cm 格、已知空闲与确认净空；实际移动半径明显小于 50 cm 上限。没有证明完全重建被遮挡的远墙。",745,16,24)
    b.para(36,310,"3. 用户要求：保留主分支 5 cm 近障模式，缺失/无效回波仅跳过观测；沿用 IMU 暂停恢复与真实车端停车信号。总预算 120 s、最多 5 个观测位置，避免任务无限延续。",745,16,24)
    b.para(36,220,"4. 验证边界：二维声束取最近几何交点，噪声、打滑和 gyro 比例误差为设计假设，非独立实车测量。合成 Java 植物与生产 C 测试分开；APK 编译通过不代表手机与实车验收。未改 MCU 固件，无新增 MCU 建图负载。",745,16,24)
    b.para(36,128,"5. 操作限制：会话地图暂存内存，断开或切后台结束采集。结束前导出 CSV；同一会话内可反复人工/自主切换。先在可监督场地检查回位真值，定位或返程不可用时人工接管。",745,15,23)
    b.finish_page();b.save()
def operation(out,variant,commit):
    b=Book(out,"OPERATION GUIDE")
    b.header("获取分支、编译与安装","实验版 · 原 App 入口和固件保持不变")
    b.txt(36,471,"01  获取代码",17,TEAL)
    y=b.code(36,456,770,["git fetch origin","git switch -c dev/manual-active-sonar-mapping --track origin/dev/manual-active-sonar-mapping","bash patrol/android/build.sh"])
    b.para(36,y-20,"已有本地同名分支时使用 git switch dev/manual-active-sonar-mapping，再 git pull --ff-only。需要 JDK 17+、Android SDK platform 35、build-tools 35.0.0 和可访问 ARCore 下载源。",765,13,19)
    b.txt(36,324,"02  安装 APK",17,TEAL)
    b.code(36,309,770,["# Build output","patrol/dist/patrol-debug.apk"])
    b.para(36,245,"优先从 GitHub Actions 的 Hybrid Sonar Validation 成功运行下载 patrol-hybrid-debug artifact。该 APK 为独立包名 org.embeddedcars.patrol.hybrid；关闭原 App 再连接。不要安装仓库里原先跟踪的旧 APK。",765,14,21)
    b.para(36,163,"03  连接与硬件：当前 K 协议、自动扫描、超声开启、IMU 就绪，且地图起点已确认。现有匹配固件无需为本功能烧录；若必须升级，遵守 AGENTS.md 电源确认流程。",765,14,21,TEAL)
    b.para(36,85,"版本：V"+str(variant)+"；验证源码 "+commit[:12]+"。本地同包名 APK 必须使用原签名才能覆盖安装，不要为安装而卸载旧 App。",765,12,17,MUTED)
    b.finish_page()
    b.header("开始混合建图：一张地图，多次局部补图","新入口「混合图」；旧「建图」「自主探索」「语音」等功能独立保留")
    labels=[("1","混合图 → 开始新的人工建图会话","建立 8 m × 8 m / 5 cm 概率地图"),
            ("2","用原有按键人工移动","停车约 4 秒，等待有效观测"),
            ("3","混合图 → 在当前位置自主补图并返回","确认初始 40 cm 净空，启动任务"),
            ("4","手机选点、运动、停车观测","MCU 执行 K 指令；缺失回波跳过"),
            ("5","返回估计起点并恢复朝向","继续人工移动；重复步骤 3")]
    for i,(num,title,sub) in enumerate(labels):
        y=448-i*78
        b.c.setFillColor(HexColor(BG));b.c.roundRect(60,y-44,714,61,7,fill=1,stroke=0)
        b.c.setFillColor(HexColor(TEAL));b.c.circle(82,y-12,13,fill=1,stroke=0)
        b.txt(78,y-17,num,13,"#FFFFFF","Helvetica-Bold")
        b.txt(104,y-5,title,17);b.txt(104,y-28,sub,12,MUTED)
        if i<4:
            b.c.setStrokeColor(HexColor(TEAL));b.c.line(420,y-44,420,y-61)
            b.c.line(416,y-57,420,y-61);b.c.line(424,y-57,420,y-61)
    b.txt(36,55,"120 秒总预算 · 50 cm 活动上限 · 最多 5 个观测位置（含起点）；真车回位必须现场核验。",11,MUTED)
    b.finish_page()
    b.header("查看、停止与导出","地图状态、现有保护、异常回位")
    items=[("查看共享概率地图","红色：占据；白色：空闲；灰色：未知；黄色：弱占据；绿色：关键帧轨迹；蓝点：最近任务起点。"),
           ("停止自主任务（保留地图）","可用新入口或原停车按钮；等待车端停车后人工接管。回波无效不单独终止；实际障碍、SW1、驱动反馈按现有保护停车。"),
           ("结束会话并导出 CSV","选择文件保存位置，输出 25,600 行 x_m、y_m、probability、seen、occupancy。100 占据，0 空闲，-1 未知。"),
           ("保留原始数据","原「导出日志」可导出 TSV。切后台/断开或坐标归零结束采集；退出进程前导出。不同会话不会自动续接旧坐标。")]
    for i,(title,desc) in enumerate(items):
        y=460-i*100;b.c.setFillColor(HexColor(BG));b.c.roundRect(36,y-66,770,82,7,fill=1,stroke=0);b.txt(50,y-4,title,17,TEAL);b.para(50,y-28,desc,740,13,19)
    b.txt(36,58,"实车验收：用尺或固定相机独立测量回位位置和角度；实验版需目视监护，返程受阻时人工取回。",12,MUTED)
    b.finish_page();b.save()
def main():
    a=argparse.ArgumentParser();a.add_argument("results",type=Path);a.add_argument("protocol",type=Path);a.add_argument("--variant",type=int,required=True);a.add_argument("--commit",required=True);a.add_argument("--emit-base64",action="store_true");args=a.parse_args()
    out=args.results/"hybrid_algorithm_report.pdf";op=args.results/"hybrid_operation_guide.pdf"
    algorithm(args.results,json.loads(args.protocol.read_text()),args.variant,args.commit,out)
    operation(op,args.variant,args.commit)
    for p in (out,op):
        data=p.read_bytes();digest=hashlib.sha256(data).hexdigest()
        print("HYBRID_REPORT_SHA256",p.name,digest,len(data))
        if args.emit_base64:
            s=base64.b64encode(data).decode("ascii")
            for i,start in enumerate(range(0,len(s),3000)):print("HYBRID_PDF",p.name,i,s[start:start+3000])
            print("HYBRID_PDF_END",p.name,len(s))
if __name__=="__main__":main()
