"""STEP05: offline analysis. Outputs are trajectory tables, not motor commands."""
import argparse,csv,json,subprocess,time
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser(description=__doc__)
root=Path(__file__).resolve().parents[1]
p.add_argument('--source',type=Path,default=Path('examples/step04'))
p.add_argument('--out',type=Path)
p.add_argument('--tol',type=float,default=.25,help='max linear interpolation deviation, degrees')
p.add_argument('--no-video',action='store_true')
a=p.parse_args()
src=(root/a.source).resolve()
out=a.out or root/'results/step05'/src.name/str(time.time_ns())
def read(name):
    with (src/name).open() as f:return list(csv.DictReader(f))
r=read('joint_angles.csv')
init=read('initial_angles.csv')
meta=json.loads((src/'summary.json').read_text())
ik=np.loadtxt(src/'ik.csv',delimiter=',',skiprows=1)
t=np.array([float(v['time_s']) for v in r])
phase=np.array([v['phase'] for v in r])
frame=np.array([float(v['source_frame']) for v in r])
def cols(pattern):
    return np.array([[float(v[f'ID{i}_{pattern}_deg']) for i in range(1,7)] for v in r])
c,s=cols('ctrl'),cols('sim')
if not np.all(np.isfinite(np.c_[t,c,s,frame])) or not np.all(np.diff(t)>0) or not 0<a.tol<10: p.error('invalid data or tolerance')
def check(x,y):
    np.testing.assert_allclose(x,y,rtol=1e-7,atol=1e-7)
check(s-s[0],cols('from_start'))
check(np.diff(s,axis=0,prepend=s[:1]),cols('increment'))
check(s[0],meta['initial_deg']);check(t[-1],meta['duration_s'])
check(float(r[-1]['rise_mm']),meta['final_mm'])
travel=lambda v: abs(np.diff(v,axis=0)).sum(axis=0)
check(travel(s),meta['travel_deg'])
check([int(v['id']) for v in init],range(1,7))
for key,val in zip(['start_deg','end_deg','net_deg','travel_deg'],[s[0],s[-1],s[-1]-s[0],travel(s)]):
    check([float(v[key]) for v in init],val)
check(ik[:,0],np.arange(50))
ix=[np.argmin(abs(frame-f)) for f in ik[:,0]]
check(frame[ix],ik[:,0]);check(c[ix,:5],np.degrees(ik[:,1:6]))
# Preserve phase boundaries and every direction reversal, then simplify in joint space.
ends=np.r_[np.flatnonzero(phase[:-1]!=phase[1:]),len(t)-1]
keep=set([0,*ends])
for v in c.T:
    diff=np.diff(v); nz=np.flatnonzero(abs(diff)>1e-8)
    keep.update(nz[1:][diff[nz[1:]]*diff[nz[:-1]]<0])
edges=sorted(keep)
stack=list(zip(edges,edges[1:]))
while stack:
    i,j=stack.pop()
    if j<=i+1:continue
    u=(t[i:j+1]-t[i])/(t[j]-t[i])
    err=abs(c[i:j+1]-c[i]-u[:,None]*(c[j]-c[i])).max(axis=1)
    k=i+int(err.argmax())
    if err.max()>a.tol:
        keep.add(k);stack.extend([(i,k),(k,j)])
idx=np.array(sorted(keep))
fit=np.array([np.interp(t,t[idx],v[idx]) for v in c.T]).T
peak=float(abs(fit-c).max())
if peak>a.tol+1e-8: raise ValueError('compression error')
check(travel(c[idx]),travel(c))
out.mkdir(parents=True,exist_ok=True)
def write(name,head,rows):
    with (out/name).open('w',newline='') as f:
        w=csv.writer(f);w.writerow(head)
        for row in rows:w.writerow([('' if not np.isfinite(v) else round(float(v),8)) if isinstance(v,(float,np.floating)) else v for v in row])
def table(name,ids):
    ids=np.asarray(ids);v=c[ids];u=s[ids]
    delta=lambda x:np.diff(x,axis=0,prepend=x[:1])
    blocks=[v,delta(v),v-v[0],u,delta(u),u-u[0]]
    tags=['ctrl_deg','ctrl_delta_deg','ctrl_from_start_deg','sim_deg','sim_delta_deg','sim_from_start_deg']
    head=['time_s','phase','source_frame']+[f'ID{j}_{tag}' for tag in tags for j in range(1,7)]
    write(name,head,([t[i],phase[i],frame[i],*row] for i,row in zip(ids,np.hstack(blocks))))
table('keyframes.csv',idx)
table('phases.csv',np.unique(np.r_[0,ends]))
table('full_relative.csv',np.arange(len(t)))
write('initial_pose.csv',['id','joint','sim_start_deg','ctrl_start_deg','sim_end_deg','ctrl_net_deg','ctrl_travel_deg','sim_net_deg','sim_travel_deg','peak_ctrl_sim_gap_deg'],
      ([j+1,v['joint'],s[0,j],c[0,j],s[-1,j],c[-1,j]-c[0,j],travel(c)[j],s[-1,j]-s[0,j],travel(s)[j],abs(c[:,j]-s[:,j]).max()] for j,v in enumerate(init)))
stats=dict(samples=len(t),ik_frames=len(ix),keyframes=len(idx),reduction_pct=100*(1-len(idx)/len(t)),
           tolerance_deg=a.tol,max_reconstruction_deg=peak,
           per_joint_error_deg=abs(fit-c).max(axis=0).tolist(),
           ctrl_travel_deg=travel(c).tolist(),sim_travel_deg=travel(s).tolist(),
           source_held=meta.get('held'),source_final_mm=meta['final_mm'],
           note='Simultaneous targets. Error is measured on interpolated controls only. ID6 is a hinge angle in degrees. Physical calibration pending.')
(out/'summary.json').write_text(json.dumps(stats,indent=2))
print(json.dumps(stats,indent=2))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axes=plt.subplots(3,2,figsize=(12.8,7.2),dpi=100,sharex=True)
fig.subplots_adjust(top=.86,left=.07,bottom=.1,right=.97,wspace=.16,hspace=.39)
fig.text(.065,.935,'SO-101    /    STEP 05     Relative joint angles (deg)',fontsize=17,color='#142d45')
for j,ax in enumerate(axes.flat):
    for i,b in enumerate(ends):
        if i%2:ax.axvspan(t[ends[i-1]],t[b],color='#eef4f7')
    for v,col,ls,l in [(s,'#d05123','-','MuJoCo'),(c,'#007878','--','Target')]:
        ax.plot(t,v[:,j]-v[0,j],ls,color=col,label=l,lw=1.7)
    ax.scatter(t[idx],c[idx,j]-c[0,j],s=8,color='#132d48',label='Keyframes',zorder=4)
    ax.set_title(f"ID{j+1}   {init[j]['joint']}     |     start {s[0,j]:.2f}°",loc='left',fontsize=11)
    if np.ptp(s[:,j])<.01 and np.ptp(c[:,j])<.01: ax.set_ylim(-.1,.1)
    ax.set_xlim(0,t[-1]);ax.grid(alpha=.15);ax.spines[['top','right']].set_visible(False)
    if j>=4:ax.set_xlabel('Time (s)')
fig.legend(*axes.flat[0].get_legend_handles_labels(),loc='upper right',bbox_to_anchor=(.98,.98),ncol=3,frameon=False)
fig.savefig(out/'relative_angles.png')
if not a.no_video:
    from PIL import Image,ImageDraw
    bg=Image.open(out/'relative_angles.png').convert('RGB')
    import shutil
    encoder=shutil.which('ffmpeg')
    if not encoder:
        import imageio_ffmpeg
        encoder=imageio_ffmpeg.get_ffmpeg_exe()
    proc=subprocess.Popen([encoder,'-v','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','10','-i','-','-c:v','libx264','-pix_fmt','yuv420p','-movflags','+faststart',str(out/'angles.mp4')],stdin=subprocess.PIPE)
    try:
        for ts in np.linspace(0,t[-1],round(t[-1]*10)+1):
            i=np.argmin(abs(t-ts));im=bg.copy();d=ImageDraw.Draw(im)
            d.text((86,60),f'{ts:4.1f} s    {phase[i]}    |    Cube rise {float(r[i]["rise_mm"]):+.1f} mm',fill='#132d48')
            for ax in axes.flat:
                x=ax.transData.transform((ts,0))[0]
                d.line((x,720-ax.bbox.y1,x,720-ax.bbox.y0),fill='#994184',width=2)
            proc.stdin.write(im.tobytes())
    finally:
        proc.stdin.close()
        if proc.wait():raise RuntimeError('ffmpeg failed')
print('STEP 05 OFFLINE COMPLETE',out)
