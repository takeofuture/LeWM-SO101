"""STEP06. Offline FK only. No hardware points or commands."""
import argparse, csv, json, time, subprocess
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import shutil

root=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser()
p.add_argument('--model',type=Path,default=root/'external/mujoco_menagerie/robotstudio_so101/so101.xml')
p.add_argument('--source',type=Path,default=Path('examples/step05'))
p.add_argument('--out',type=Path)
p.add_argument('--no-video',action='store_true')
a=p.parse_args()
import mujoco as mj
src=(root/a.source).resolve()
out=a.out or root/'results/step06'/src.name/str(time.time_ns())
print('OUTPUT',out,flush=True)
out.mkdir(parents=True,exist_ok=False)
m=mj.MjModel.from_xml_path(str(a.model))
d=mj.MjData(m)
j=m.joint('gripper')
lo,hi=np.degrees(j.range)
fixed=['fixed_jaw_box'+str(i) for i in range(3,8)]
moving=['moving_jaw_box2','moving_jaw_box3']
for names,side in [(fixed,'fixed'),(moving,'moving')]:
    names.extend(f'{side}_jaw_sph_tip{i}' for i in range(1,4))
pairs=[(m.geom(x).id,m.geom(y).id) for x in fixed for y in moving]
tips=[m.geom(n[-3]).id for n in (fixed,moving)]
def measure(q):
    if not lo-1e-5<=q<=hi+1e-5: raise ValueError(q)
    d.qpos[j.qposadr[0]]=np.radians(q)
    mj.mj_forward(m,d)
    r,s=m.geom_size[tips,0]
    x,y=d.geom_xpos[tips]
    v=(y-x)/np.linalg.norm(y-x)
    line=np.r_[x+r*v,y-s*v]
    dist,i,k=min((mj.mj_geomDistance(m,d,i,k,1.,None),i,k) for i,k in pairs)
    nearest=np.empty(6)
    mj.mj_geomDistance(m,d,i,k,1.,nearest)
    return dict(angle_deg=float(q),tip_gap_mm=float(1000*(np.linalg.norm(y-x)-r-s)),
                pad_min_signed_mm=float(1000*dist),fixed_geom=m.geom(i).name,moving_geom=m.geom(k).name),line,nearest

def save(name,rows):
    with (out/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

with (src/'full_relative.csv').open() as f:
    samples=list(csv.DictReader(f))
ends={r['phase']:r for r in samples}
phases=[]
for phase,r in ends.items():
    q=float(r['ID6_sim_deg'])
    u=float(r['ID6_ctrl_deg'])
    info=measure(q)[0]
    phases.append(dict(phase=phase,time_s=r['time_s'],ctrl_deg=u,**info))
    print(phase,'ctrl / sim / tip mm / pad mm',*[round(t,3) for t in (u,q,info['tip_gap_mm'],info['pad_min_signed_mm'])])
save('phases.csv',phases)
grid=np.arange(np.ceil(lo*10),np.floor(hi*10)+1)/10
grid=np.unique(np.clip(np.r_[lo,grid,hi],lo,hi))
mapping=[measure(q)[0] for q in grid]
save('mapping.csv',mapping)

def export_keys():
    with (src/'keyframes.csv').open() as f:
        keys=list(csv.DictReader(f))
    rows=[]
    for k in keys:
        row={n:k[n] for n in ('time_s','phase','source_frame')}
        for tag in ('ctrl','sim'):
            angle=float(k[f'ID6_{tag}_deg'])
            info=measure(angle)[0]
            row[f'{tag}_deg']=angle
            for field in ('tip_gap_mm','pad_min_signed_mm'):
                row[f'{tag}_{field}']=info[field]
        rows.append(row)
    save('keyframe_gaps.csv',rows)
    return len(rows)

count=export_keys()
gaps=[r['tip_gap_mm'] for r in mapping]
used=[measure(float(row['ID6_sim_deg']))[0]['tip_gap_mm'] for row in samples]
print('SIM tip range mm',min(gaps),max(gaps))
print('Trajectory tip range mm',min(used),max(used))
# A separate blank sheet for measured, unloaded positions in STEP07.
sheet=[dict(direction=direction,point_readback='',tip_gap_mm='',notes='')
       for direction in ('opening','closing') for _ in range(15)]
save('step07_template.csv',sheet)
(out/'summary.json').write_text(json.dumps(dict(model=str(a.model),source=str(src),keyframes=count,tip_range_mm=[min(gaps),max(gaps)],trajectory_tip_range_mm=[min(used),max(used)],version=mj.__version__,
    range_deg=[lo,hi],fixed=fixed,moving=moving,tip='tip1 sphere surfaces along center line',
    pad='Minimum signed distance among listed distal collision proxies only. Negative = overlap.',
    note='FK sweep, not feasible motion or cube capacity. No point conversion.',samples=len(samples)),indent=2))

def font(size):
    try: return ImageFont.truetype('DejaVuSans.ttf',size)
    except OSError: return ImageFont.load_default()
big,small=font(27),font(19)
# Project visual mesh vertices in fixed jaw coordinates, looking along Y.
meshes=[]
for i in range(m.ngeom):
    if m.geom_type[i]!=mj.mjtGeom.mjGEOM_MESH or m.geom_contype[i] or m.geom_conaffinity[i]: continue
    if m.body(m.geom_bodyid[i]).name not in ('gripper','moving_jaw_so101_v1'): continue
    k=m.geom_dataid[i]
    start=m.mesh_vertadr[k]
    meshes.append((i,m.mesh_vert[start:start+m.mesh_vertnum[k]].copy()))
def render(q,title):
    row,tip,pad=measure(q)
    b=d.body('gripper')
    def xy(points):
        local=(points.reshape(-1,3)-b.xpos)@b.xmat.reshape(3,3)
        return np.rint(local[:,[0,2]]*[4100,-4100]+[210,75]).astype(int)
    arr=np.full((540,960,3),[13,26,44],dtype=np.uint8)
    for i,verts in meshes:
        x,y=xy(verts@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]).T
        valid=(x>=0)&(x<960)&(y>=60)&(y<540)
        arr[y[valid],x[valid]]=[127,154,182]
    im=Image.fromarray(arr)
    pen=ImageDraw.Draw(im)
    pen.text((22,15),'STEP 06    /    SO-101    /    '+title,font=big,fill='white')
    for n,(line,key,label,color) in enumerate([(tip,'tip_gap_mm','Tip gap','#55dfdc'),(pad,'pad_min_signed_mm','Pad minimum','#ffc460')]):
        coords=xy(line).tolist()
        pen.line([tuple(pt) for pt in coords],fill=color,width=3)
        for x,y in coords: pen.ellipse((x-4,y-4,x+4,y+4),fill=color)
        pen.text((661,225+n*75),label,font=small,fill=color)
        pen.text((661,250+n*75),f'{row[key]:.2f} mm',font=big,fill=color)
    pen.text((661,151),f'ID6   {q:.2f} deg',font=big,fill='white')
    pen.text((661,418),'Side projection',font=small,fill='white')
    pen.text((661,448),'3D distances  /  FK only',font=small,fill='white')
    return im
render(float(ends['HOLD']['ID6_sim_deg']),'HOLD geometry').save(out/'angles.png')
for phase in ('INITIAL','OPEN','GRIP','HOLD'):
    render(float(ends[phase]['ID6_sim_deg']),phase).save(out/(phase.lower()+'.png'))
if a.no_video:
    print('STEP06 SIM ONLY',out)
    raise SystemExit(0)
encoder=shutil.which('ffmpeg')
if not encoder:
    import imageio_ffmpeg
    encoder=imageio_ffmpeg.get_ffmpeg_exe()
with subprocess.Popen([encoder,'-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','960x540','-r','20','-i','-','-c:v','libx264','-pix_fmt','yuv420p','-movflags','+faststart',str(out/'gripper.mp4')],stdin=subprocess.PIPE) as proc:
    times=np.array([float(r['time_s']) for r in samples])
    for ts in np.linspace(0,times[-1],round(times[-1]*20)+1):
        r=samples[np.argmin(abs(times-ts))]
        proc.stdin.write(render(float(r['ID6_sim_deg']),r['phase']+'    '+r['time_s'][:5]+' s').tobytes())
if proc.returncode: raise RuntimeError('ffmpeg failed')
print('STEP06 SIM ONLY',out)
