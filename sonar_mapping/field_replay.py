"""Read-only replay of existing Patrol TSV (I/P/K/W/H). No network, no motor output.
Real input uses already-fused MCU odometry; only C..G are valid, not encoder-only A/B.
"""
import argparse, json, pathlib, math
import numpy as np
from mapping import run, wrap, TRACK, CELL, OCC, FREE


def parse_tsv(path):
    records=[]; last_board=None
    for line in pathlib.Path(path).read_text(encoding='utf-8-sig').splitlines():
        v=line.split('\t',3)
        if len(v)<4:continue
        if v[2].startswith('#GAP') or '#GAP' in v[3]:raise ValueError('Logger gap; export a continuous session')
        if v[2].startswith('#'):continue
        a=v[3].split(); command=v[2].split()
        if not a or a[0]!='T':continue
        if len(a)<64:raise ValueError('Need dual-wheel W/H/I/P/K telemetry')
        try:n=[int(x) for x in a[1:]]
        except ValueError:raise ValueError('Malformed telemetry frame') from None
        protocol=next((x for x in command if x in ('W','H','I','P','K')),None)
        if protocol is None:raise ValueError('Missing protocol prefix in request')
        if len(n)<63:raise ValueError('Short telemetry')
        # n is indexed one lower than the full protocol including T.
        board=n[20]; p=np.array([n[2]/1000,n[3]/1000,math.radians(n[4]/(1000 if protocol=='P' else 1))])
        if last_board is not None:
            if board<last_board:raise ValueError('Board reset or clock wrap; split log')
            if board==last_board:continue
            if board-last_board>1000:raise ValueError('Telemetry gap >1 s; split log')
        last_board=board
        ready=bool(n[24]); fault=n[52]; stationary=n[1] in (0,6) and n[43]==0 and n[44]==0 and ready and fault==0
        counts=(n[21],n[36]); beams=[]
        for j in (5,10,15):
            t,mm,x,y,angle=n[j:j+5]; beams.append((t,mm,math.radians(angle)))
        if not ready or fault:raise ValueError('IMU/fault state in session; split after recovery')
        records.append((board,p,stationary,counts,beams))
    if len(records)<5:raise ValueError('No usable complete telemetry')
    return records


def collect(records):
    """Keyframes only on settled stops; groups independent fresh beams by direction."""
    start=records[0][1].copy(); start[2]=wrap(start[2]); frames=[]; pending=[]; scans={}; previous=records[0]; settle=None; seen=set(); frozen=None
    def flush():
        nonlocal pending,scans
        if not scans:return
        scan=[]
        for bearing,values in scans.items():
            if len(values)<2 or max(values)-min(values)>.09:continue
            scan.append([math.radians(bearing),float(np.median(values)),min(1.,len(values)/3)])
        if len(scan)>=2:
            frames.append({'motion':pending,'scan':scan});pending=[]
        scans={}
    for board,p,st,counts,beams in records:
        oldb,oldp,oldst,oldcounts,_=previous; dtheta=wrap(p[2]-oldp[2]);delta=p[:2]-oldp[:2]
        if np.linalg.norm(delta)>.25 or abs(dtheta)>math.radians(60):raise ValueError('Odometry discontinuity; split log')
        stationary=st and counts==oldcounts and np.linalg.norm(delta)<.002 and abs(dtheta)<math.radians(1)
        if not stationary:
            flush();settle=None;frozen=None
        elif settle is None:settle=board;frozen=p.copy()
        # MCU fused pose -> relative arc. Do not integrate sparse raw gyro again.
        s=float(delta@np.array([math.cos(oldp[2]+dtheta/2),math.sin(oldp[2]+dtheta/2)]))/float(np.sinc(dtheta/(2*np.pi)))
        if abs(s)>1e-7 or abs(dtheta)>1e-7:pending.append([s-TRACK*dtheta/2,s+TRACK*dtheta/2,dtheta])
        if stationary and board-settle>=500:
            for t,mm,a in beams:
                key=(t,round(a,5))
                if t<settle+500 or t>board or board-t>800 or key in seen or not 30<=mm<=2000:continue
                seen.add(key);bearing=round(math.degrees(wrap(a-frozen[2])))
                if abs(bearing)>55:continue
                scans.setdefault(bearing,[]).append(mm/1000)
        previous=(board,p,st,counts,beams)
    flush()
    if not frames:raise ValueError('No stationary keyframes: hold each stop 4 seconds in automatic scan mode')
    return frames,start


def main():
    p=argparse.ArgumentParser();p.add_argument('input');p.add_argument('--mode',choices=list('CDEFG'),default='C');p.add_argument('--out',default='field_result');p.add_argument('--anchor',type=float,nargs=3,metavar=('X_M','Y_M','YAW_DEG'));args=p.parse_args()
    frames,start=collect(parse_tsv(args.input));anchor=None if args.anchor is None else [args.anchor[0],args.anchor[1],math.radians(args.anchor[2])]
    if args.mode in 'FG' and anchor is None:raise ValueError('Loop mode needs independently surveyed last scan pose, x y yaw in board coordinates')
    out=pathlib.Path(args.out);out.mkdir(parents=True,exist_ok=True); origin=(start[0]-4,start[1]-4)
    r=run(frames,args.mode,start,anchor,origin)
    np.savez_compressed(out/'map.npz',**r)
    cells=np.full(r['prob'].shape,-1,dtype=int);cells[r['prob']>=OCC]=100;cells[r['prob']<=FREE]=0
    np.savetxt(out/'occupancy.csv',cells,fmt='%d',delimiter=',')
    (out/'replay.json').write_text(json.dumps({'frames':frames,'start':start.tolist(),'anchor':anchor,'origin':origin},allow_nan=False))
    import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    state=np.where(cells==0,2,np.where(cells==100,0,1));extent=[origin[0],origin[0]+8,origin[1],origin[1]+8]
    fig,ax=plt.subplots(figsize=(7,7));ax.imshow(state,origin='lower',extent=extent,cmap=ListedColormap(['#202833','#d9dce0','#f9fbfc']),vmin=0,vmax=2);ax.plot(*r['track'][:,:2].T,color='#087e8b',lw=1.5);ax.set(xlabel='x (m)',ylabel='y (m)',title=f'{args.mode} | {len(frames)} stopped scans');fig.savefig(out/'map.png',dpi=170,bbox_inches='tight');plt.close(fig)
    print(f'{len(frames)} keyframes; map matches={r["matches"]}; loop={r["closed"]}; saved {out}')

if __name__=='__main__':main()
