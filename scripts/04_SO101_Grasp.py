"""STEP04. MuJoCo only. Free cube, fixed pan and roll targets, ID6 commanded by phase."""
import argparse, csv, json, os, time, subprocess as sp
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--source',default='examples/step03')
p.add_argument('--frames',type=Path,default=ROOT/'examples/step02/mpc_frames.npy',help='Optional UR5e comparison frames')
p.add_argument('--model',type=Path,default=ROOT/'external/mujoco_menagerie/robotstudio_so101/so101.xml')
p.add_argument('--gl',default='egl')
p.add_argument('--cube-mm',type=float,default=50)
p.add_argument('--mass-g',type=float,default=50,help='assumed mass')
p.add_argument('--x',type=float,default=210,help='cube center mm, Y=0')
p.add_argument('--platform-mm',type=float,default=0)
p.add_argument('--close',type=float,default=.35,help='jaw target rad')
p.add_argument('--no-video',action='store_true')
p.add_argument('--fps',type=int,choices=[5,10,25],default=25)
a=p.parse_args()
os.environ['MUJOCO_GL']=os.environ['PYOPENGL_PLATFORM']=a.gl
import mujoco as mj
src=(ROOT/a.source).resolve()
out=ROOT/'results/step04'/src.name/str(time.time_ns())
out.mkdir(parents=True)
print('OUTPUT',out,flush=True)
r=np.loadtxt(src/'ik.csv',delimiter=',',skiprows=1)
meta=json.loads((src/'summary.json').read_text())
if meta['branch_frame']!=24 or r.shape!=(50,16):
    raise ValueError('Expected STEP03 ik.csv with 50 rows and branch at F24')
if not np.array_equal(r[:,0],np.arange(50)) or not np.isfinite(r).all(): raise ValueError('Expected STEP03 frames 0..49')
if a.mass_g<=0 or a.cube_mm<=0 or a.platform_mm<0: p.error('Invalid object dimensions')
offset=r[:,1:4]-r[24,1:4]
half=a.cube_mm/2
cx=a.x
h=a.platform_mm
cube=np.array([cx,0,h+half])
xml=ET.parse(a.model).getroot()
xml.find('compiler').set('meshdir',str(a.model.resolve().parent/'assets'))
w=xml.find('worldbody')
ET.SubElement(w,'light',pos='.25 -.4 .9',dir='0 .4 -1',diffuse='.8 .8 .8')
ET.SubElement(w,'geom',name='floor22',type='plane',size='1 1 .01',rgba='.18 .26 .34 1')
if h:
    ET.SubElement(w,'geom',name='platform22',type='box',size=f'.046 .046 {h/2000}',pos=f'{cx/1000} 0 {h/2000}',rgba='.4 .53 .57 1')
b=ET.SubElement(w,'body',name='cube22',pos=' '.join(map(str,cube/1000)))
ET.SubElement(b,'freejoint',name='cube_free')
ET.SubElement(b,'geom',name='cube_geom',type='box',size=' '.join([str(half/1000)]*3),
              mass=str(a.mass_g/1000),rgba='.95 .15 .18 1',friction='1 .005 .0001')
m=mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
names='shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper'.split()
assert m.nq==13 and m.nu==6 and m.neq==0 and m.opt.gravity[2]<0
assert [m.joint(i).name for i in range(6)]==[m.actuator(i).name for i in range(6)]==names
assert m.actuator_ctrlrange[5,0]<=a.close<1.15<=m.actuator_ctrlrange[5,1]
kin=mj.MjData(m)
lo=np.maximum(m.jnt_range[:5,0],m.actuator_ctrlrange[:5,0])
hi=np.minimum(m.jnt_range[:5,1],m.actuator_ctrlrange[:5,1])
def fk(q):
    kin.qpos[:5]=q
    mj.mj_forward(m,kin)
    site=kin.site('gripperframe')
    return site.xpos.copy()*1000,site.xmat.copy().reshape(3,3)
seed=r[24,4:9].copy()
_,orient=fk(seed)
def plan(depth,gap):
    # Find the constant pan/roll needed for the fixed fingertip to clear the near cube face.
    def residual(q):
        pos,R=fk(q)
        tip=kin.geom('fixed_jaw_sph_tip1').xpos*1000
        return np.r_[pos[0]-cx,pos[2]-h-depth,tip[1]+half+gap,40*(R-orient).ravel()]
    q=least_squares(residual,seed,bounds=(lo,hi)).x
    origin,R0=fk(q)
    path=np.empty((50,5));path[24]=q
    errors=[];angles=[]
    for indices in (range(23,-1,-1),range(25,50)):
        last=q.copy()
        for k in indices:
            goal=origin+offset[k]
            def loss(v):
                u=last.copy();u[1:4]=v
                pos,R=fk(u)
                return np.r_[(pos-goal)[[0,2]],15*(R-R0).ravel(),.5*(v-last[1:4])]
            last[1:4]=least_squares(loss,last[1:4],bounds=(lo[1:4],hi[1:4])).x
            path[k]=last
            pos,R=fk(last)
            errors.append(np.linalg.norm(pos-goal))
            angles.append(np.degrees(Rotation.from_matrix(R.T@R0).magnitude()))
    return path,origin,max(errors),max(angles)
fixed=m.body('gripper').id
jaw=m.body('moving_jaw_so101_v1').id
bid=m.body('cube22').id
dt=m.opt.timestep
def trial(path):
    d=mj.MjData(m)
    d.qpos[:6]=d.ctrl[:]=np.r_[path[0],r[0,9]]
    mj.mj_forward(m,d)
    records=[]
    def record(phase,f):
        hit=set();other=0
        for c in d.contact:
            if c.efc_address<0: continue
            i,j=m.geom_bodyid[[c.geom1,c.geom2]]
            if bid in (i,j): hit.add(int(j if i==bid else i))
            elif i!=j and not ({i,j}=={0,m.body('base').id}): other+=1
        xyz=d.xpos[bid]*1000
        ee=d.site('gripperframe').xpos*1000
        records.append([d.time,phase,f,*xyz,*ee,xyz[2]-cube[2],int(0 in hit),int(fixed in hit),int(jaw in hit),
                        int(fixed in hit and jaw in hit),other,*d.ctrl,*d.qpos])
    def segment(phase,duration,ctrl,f0,f1):
        start=d.ctrl.copy()
        n=round(duration/dt)
        for i in range(1,n+1):
            u=i/n
            v=u*u*(3-2*u) if phase in ('OPEN','CLOSE') else u
            d.ctrl[:]=start+(ctrl-start)*v
            mj.mj_step(m,d)
            mj.mj_forward(m,d)
            if not np.isfinite(d.qpos).all() or abs(d.time-len(records)*dt)>1e-5: raise RuntimeError('Unstable physics')
            record(phase,f0+u*(f1-f0))
    record('INITIAL',0)
    segment('INITIAL',.4,d.ctrl.copy(),0,0)
    segment('OPEN',.6,np.r_[path[0],1.15],0,0)
    for k in range(1,25): segment('APPROACH' if k<=12 else 'DESCEND',.2,np.r_[path[k],1.15],k-1,k)
    segment('CLOSE',.6,np.r_[path[24],a.close],24,24)
    segment('GRIP',.4,d.ctrl.copy(),24,24)
    for k in range(25,50): segment('LIFT',.2,np.r_[path[k],a.close],k-1,k)
    segment('HOLD',1.,d.ctrl.copy(),49,49)
    hold=np.array([row[9:15] for row in records if row[1]=='HOLD'])
    pre=next(row for row in reversed(records) if row[1]=='DESCEND')
    stats=dict(hold_min_mm=float(min(hold[:,0])),hold_both_fraction=float(hold[:,4].mean()),
               hold_support_fraction=float(hold[:,1].mean()),peak_mm=float(max(x[9] for x in records)),
               final_mm=float(records[-1][9]),preclose_shift_mm=float(np.linalg.norm(pre[3:6]-cube)),
               non_cube_contact_steps=sum(int(x[14]>0) for x in records))
    stats['held']=bool(stats['hold_min_mm']>=.7*offset[-1,2] and stats['hold_both_fraction']>=.9 and not hold[:,1].any())
    return stats,records
path,origin,error,ang=plan(half*.8,3)
stats,rows=trial(path)
ctrl=np.degrees(np.array([x[15:21] for x in rows]))
act=np.degrees(np.array([x[21:27] for x in rows]))
diff=act-act[0]
travel=np.abs(np.diff(act,axis=0)).sum(axis=0)
stats.update(source_scale=meta['scale'],branch_frame=24,open_rad=1.15,cube_center_mm=cube.tolist(),edge_mm=a.cube_mm,assumed_mass_g=a.mass_g,
             platform_mm=h,source=str(src),version=mj.__version__,target_origin_mm=origin.tolist(),
             max_ik_xyz_mm=float(error),max_orientation_deg=float(ang),close_rad=a.close,
             initial_deg=act[0].tolist(),net_deg=diff[-1].tolist(),travel_deg=travel.tolist(),
             threshold_mm=float(.7*offset[-1,2]),duration_s=float(rows[-1][0]),
             note='SIM only. ID6 degrees are not LeRobot points. Approach, lift XZ from STEP03; grip and hold scripted.')
(out/'summary.json').write_text(json.dumps(stats,indent=2,allow_nan=False))
print(json.dumps(stats,indent=2),flush=True)
with (out/'initial_angles.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow('id joint start_deg end_deg net_deg travel_deg'.split())
    for j,name in enumerate(names):
        writer.writerow([j+1,name,act[0,j],act[-1,j],diff[-1,j],travel[j]])
with (out/'joint_angles.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow('time_s phase source_frame cube_x_mm cube_y_mm cube_z_mm ee_x_mm ee_y_mm ee_z_mm rise_mm support fixed moving both other_contacts'.split()+[f'ID{j}_{tag}_deg' for tag in ['ctrl','sim','from_start','increment'] for j in range(1,7)])
    for i,row in enumerate(rows): writer.writerow(row[:15]+[*ctrl[i],*act[i],*diff[i],*(act[i]-act[max(i-1,0)])])
np.savetxt(out/'ik.csv',np.c_[r[:,0],path],delimiter=',',header='frame,'+','.join(n+'_rad' for n in names[:5]),comments='')
np.savez_compressed(out/'replay.npz',qpos=np.array([row[21:] for row in rows]),controls_rad=np.radians(ctrl),timestep=dt)
if a.no_video:
    print('STEP 04 COMPLETE | SIM ONLY | no video',out)
    raise SystemExit(0)
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
@lru_cache(None)
def font(n):
    try: return ImageFont.truetype('DejaVuSans.ttf',n)
    except OSError: return ImageFont.load_default()
def label(im,x,y,text,size=17,color='white'):
    ImageDraw.Draw(im).text((x,y),text,fill=color,font=font(size))
import shutil
ffmpeg=shutil.which('ffmpeg')
if not ffmpeg:
    import imageio_ffmpeg
    ffmpeg=imageio_ffmpeg.get_ffmpeg_exe()
source_file=ROOT/a.frames
source=np.load(source_file,allow_pickle=False) if source_file.is_file() else None
if source is None:
    print('No STEP02 frames. Skipping only comparison.mp4')
elif source.shape!=(50,224,224,3) or source.dtype!=np.uint8:
    raise ValueError('Expected STEP02 RGB frames (50,224,224,3)')
def writer(name,width):
    return sp.Popen([ffmpeg,'-y','-v','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{width}x512','-r',str(a.fps),'-i','-','-c:v','libx264','-threads','2','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(out/(name+'.mp4'))],stdin=sp.PIPE)
m.vis.global_.offwidth=m.vis.global_.offheight=512
m.vis.quality.shadowsize=512
m.vis.quality.offsamples=0
cam=mj.MjvCamera()
mj.mjv_defaultCamera(cam)
d=mj.MjData(m)
mint='#77efcf'
vids={}
def send(name,im):
    if name not in vids: vids[name]=writer(name,im.width)
    vids[name].stdin.write(im.tobytes())
with mj.Renderer(m,height=512,width=512) as ren:
    def render(az,el,zoom=False):
        cam.azimuth=az
        cam.elevation=el
        cam.distance=.34 if zoom else .87
        cam.lookat[:]=[cx/1000,0,(h+half+29)/1000] if zoom else [.135,0,.15+h/2000]
        ren.update_scene(d,camera=cam)
        return Image.fromarray(ren.render().copy())
    try:
        seen=set()
        for v in range(round(rows[-1][0]*a.fps)+1):
            i=min(len(rows)-1,round(v/(a.fps*dt)))
            row=rows[i]
            t,phase,f=row[:3]
            d.qpos[:]=row[21:]
            d.ctrl[:]=row[15:21]
            mj.mj_forward(m,d)
            main=render(133,-20)
            for name,az,el in [('grasp_zoom',148,-14),('front',180,-12),('side',90,-10)]:
                im=render(az,el,name=='grasp_zoom')
                ImageDraw.Draw(im).rectangle((0,0,511,36),fill='#0e2339')
                label(im,8,7,f'{phase}   {t:.2f}s   Cube {row[9]:+.1f} mm   Both {row[13]}',16)
                send(name,im)
                if v==0: im.save(out/f'initial_{name}.png')
            panel=Image.new('RGB',(880,512),'#102135')
            panel.paste(main,(0,0))
            label(panel,530,16,f'STEP 04    {phase}',22,mint)
            label(panel,530,57,f'{t:.2f} s   |   Source F{f:.1f}   |   SIM',16)
            label(panel,530,100,'Joint      Start         Now          Delta',16,mint)
            for j in range(6):
                y=139+37*j
                label(panel,530,y,f'ID{j+1}')
                for px,num in zip([587,677,774],[act[0,j],act[i,j],diff[i,j]]):
                    label(panel,px,y,f'{num:+.2f}',16)
            label(panel,530,366,'Simulated angles in degrees',15)
            label(panel,530,405,f'Cube rise  {row[9]:+.2f} mm',22,mint)
            label(panel,530,447,f'Fixed {row[11]}   Moving {row[12]}   Support {row[10]}',16)
            label(panel,530,479,f'Edge {a.cube_mm:g} mm   |   Mass {a.mass_g:g} g',15)
            send('grasp_full',panel)
            next_i=min(len(rows)-1,round((v+1)/(a.fps*dt)))
            if i==len(rows)-1 or rows[next_i][1]!=phase:
                panel.save(out/(phase.lower()+'_end.png'))
            if phase not in seen:
                panel.save(out/(phase.lower()+'.png'))
                seen.add(phase)
                print(phase,flush=True)
            if source is not None:
                comp=Image.new('RGB',(1232,512),'#071624')
                comp.paste(panel,(352,0))
                j=int(np.clip(np.floor(f+1e-6),0,49))
                comp.paste(Image.fromarray(source[j]).resize((352,352)),(0,79))
                label(comp,12,20,f'UR5e    F{j:02d}',20)
                label(comp,12,451,'Shared approach' if j<24 else 'LeWM XZ MPC',17,mint)
                if phase in ['OPEN','CLOSE','GRIP','HOLD','INITIAL']: label(comp,12,479,'Source paused for SO-101',15)
                send('comparison',comp)
        panel.save(out/'final.png')
    finally:
        for enc in vids.values(): enc.stdin.close()
        codes=[enc.wait() for enc in vids.values()]
        if any(codes): raise RuntimeError(codes)
print('STEP 04 COMPLETE | SIM ONLY',out)
