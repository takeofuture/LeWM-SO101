"""STEP03 | Full SO-101 XZ transfer from STEP02. Simulation only."""
import argparse,os,json,subprocess as sp,time
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
root=Path(__file__).resolve().parent.parent
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--source',default='examples/step02')
p.add_argument('--gl',default='egl',choices=['egl','osmesa'])
p.add_argument('--model-dir',type=Path,default=root/'external/mujoco_menagerie/robotstudio_so101')
p.add_argument('--seconds',type=float,default=.2,help='SIM seconds per LeWM interval')
p.add_argument('--scales',type=float,nargs='+',default=[1,.8,.6,.5,.4,.3,.2])
p.add_argument('--clearance-mm',type=float,default=25)
a=p.parse_args()
os.environ['MUJOCO_GL']=os.environ['PYOPENGL_PLATFORM']=a.gl
import mujoco as mj

src=(root/a.source).resolve()
meta=json.loads((src/'summary.json').read_text())
o,g=int(meta['origin']),int(meta['goal'])
rel=np.loadtxt(src/'relative_full.csv',delimiter=',',skiprows=1)
frames=np.load(src/'mpc_frames.npy',allow_pickle=False)
if not (0<o<g and rel.shape==(g+1,6) and np.isfinite(rel).all()
        and np.array_equal(rel[:,0],np.arange(g+1))):
    raise ValueError('Expected contiguous STEP02 frames and six trajectory columns')
if frames.shape!=(g+1,224,224,3) or frames.dtype!=np.uint8:
    raise ValueError(f'Unexpected STEP02 frames: {frames.shape}, {frames.dtype}')
if not .05<=a.seconds<=2 or not all(np.isfinite(x) and x>0 for x in a.scales):
    p.error('Invalid timing or scales')
if not np.isfinite(a.clearance_mm): p.error('Invalid clearance')
out=root/'results/step03'/src.name/str(time.time_ns())
out.mkdir(parents=True)
print('OUTPUT',out,flush=True)
def csv(name,x,head):
    np.savetxt(out/name,x,delimiter=',',header=head,comments='',fmt='%.10g')
names='shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper'.split()
m=mj.MjModel.from_xml_path(str(a.model_dir/'scene.xml'))
box=mj.MjModel.from_xml_path(str(a.model_dir/'scene_box.xml'))
if m.nq!=6 or m.nu!=6 or [m.joint(i).name for i in range(6)]!=names or [m.actuator(i).name for i in range(6)]!=names:
    raise ValueError('Expected original Menagerie SO-101 joint and actuator order')
q0=np.array([box.key('pickup').qpos[box.joint(n).qposadr[0]] for n in names])
q0[0]=0.
lo=np.maximum(m.jnt_range[:,0],m.actuator_ctrlrange[:,0])
hi=np.minimum(m.jnt_range[:,1],m.actuator_ctrlrange[:,1])
kin=mj.MjData(m)
def fk(q):
    kin.qpos[:]=q
    mj.mj_forward(m,kin)
    site=kin.site('gripperframe')
    return site.xpos.copy()*1000,site.xmat.copy().reshape(3,3)
base,R0=fk(q0)
base[2]+=a.clearance_mm
# Fixed wrist roll gives a lateral tool offset. Preserve it and report Y separately.

def solve(scale):
    # Anchor the branch at pickup + clearance, then trace the two sides
    # separately so that the approach cannot alter the lift solution.
    targets=base+scale*(rel[:,1:4]-rel[o,1:4])
    targets[:,1]=base[1]
    rows=np.empty((g+1,16))
    def fit(i,prev,reference):
        tar=targets[i]
        def residual(x):
            q=prev.copy()
            q[1:4]=x
            pos,R=fk(q)
            return np.r_[pos-tar,12*(R-reference).ravel(),2*(x-prev[1:4])]
        sol=least_squares(residual,prev[1:4],bounds=(lo[1:4],hi[1:4]),max_nfev=150)
        q=prev.copy()
        q[1:4]=sol.x
        pos,R=fk(q)
        rows[i]=np.r_[i,tar,q,pos,np.linalg.norm(pos-tar),
            np.degrees(Rotation.from_matrix(R.T@R0).magnitude()),int(sol.success)]
        return q
    branch=fit(o,q0,R0)
    branch_R=fk(branch)[1]
    for indices,ref in [(range(o-1,-1,-1),branch_R),(range(o+1,g+1),R0)]:
        prev=branch
        for i in indices:
            prev=fit(i,prev,ref)
    return rows

trials=[]
for scale in sorted(set(a.scales),reverse=True):
    r=solve(scale)
    peak=r[:,13].max()
    rot=r[:,14].max()
    jump=np.abs(np.degrees(np.diff(r[:,4:10],axis=0))).max()
    ok=bool(r[:,15].all() and peak<=3 and rot<=10 and jump<=12)
    trials.append((scale,peak,rot,jump,int(ok),r))
    print('Scale %.2f | IK max %.3f mm | orientation %.2f deg | step %.2f deg | %s'%(scale,peak,rot,jump,ok))
csv('scale_search.csv',[v[:5] for v in trials],'scale,max_ik_mm,max_orientation_deg,max_step_deg,within_preferences')
scale,peak,rot,jump,ok,r=next((v for v in trials if v[4]),min(trials,key=lambda v:v[1]/3+v[2]/10+v[3]/12))
ok=bool(ok)
print('Selected',scale,'preview only' if not ok else 'IK preferences met')
csv('ik.csv',r,'frame,target_x_mm,target_y_mm,target_z_mm,'+','.join(n+'_rad' for n in names)+',ik_x_mm,ik_y_mm,ik_z_mm,error_mm,orientation_deg,converged')
d=mj.MjData(m)
d.qpos[:]=d.ctrl[:]=r[0,4:10]
mj.mj_forward(m,d)
dt=m.opt.timestep
steps=max(5,round(a.seconds/dt))
indices={round(t*steps/5) for t in range(1,6)}
contacts=0
def step():
    global contacts
    mj.mj_step(m,d)
    contacts+=int(d.ncon>0)
for _ in range(round(.5/dt)): step()
start=d.time
trace=[]
def record(v):
    mj.mj_forward(m,d)
    pos=d.site('gripperframe').xpos*1000
    trace.append(np.r_[v[0],d.time-start,v[1:4],pos,np.linalg.norm(pos-v[1:4]),d.ctrl,d.qpos,d.ncon])
record(r[0])
for left,right in zip(r,r[1:]):
    for k in range(1,steps+1):
        v=left+(right-left)*(k/steps)
        d.ctrl[:]=v[4:10]
        step()
        if k in indices: record(v)
t=np.array(trace)
if not np.isfinite(t).all(): raise ValueError('Non-finite simulation')
cmd=np.degrees(t[:,9:15])
act=np.degrees(t[:,15:21])
delta=act-act[0]
inc=np.diff(act,axis=0,prepend=act[:1])
csv('tracking.csv',t,'source_frame,time_s,target_x_mm,target_y_mm,target_z_mm,actual_x_mm,actual_y_mm,actual_z_mm,error_mm,'+','.join(tag+n+'_rad' for tag in ['ctrl_','sim_'] for n in names)+',contacts')
csv('joint_angles.csv',np.c_[t[:,:2],cmd,act,cmd-cmd[0],delta,inc],'source_frame,time_s,'+','.join(f'ID{i}_{tag}_deg' for tag in ['target','sim','target_from_start','sim_from_start','sim_increment'] for i in range(1,7)))
import csv as csvlib
with (out/'initial_angles.csv').open('w',newline='') as f:
    w=csvlib.writer(f)
    w.writerow('id joint initial_target_deg initial_sim_deg final_sim_deg net_deg min_delta_deg max_delta_deg travel_deg'.split())
    for j,n in enumerate(names):
        row=[cmd[0,j],act[0,j],act[-1,j],delta[-1,j],delta[:,j].min(),delta[:,j].max(),abs(inc[:,j]).sum()]
        w.writerow([j+1,n,*row])
        print('ID%d %-15s start %8.3f  end %8.3f  delta %+8.3f  travel %.3f deg'%(j+1,n,row[1],row[2],row[3],row[-1]))
stats=dict(branch_frame=o,source_frames=g+1,render_frames=len(t),clearance_mm=a.clearance_mm,base_mm=base.tolist(),video_fps=5/(steps*dt),max_step_deg=jump,branch_sim_deg=act[o*5].tolist(),source=str(src),scale=scale,ik_preferences_met=bool(ok),max_ik_mm=peak,max_orientation_deg=rot,
    fixed_target_ids=[1,5,6],initial_target_deg=cmd[0].tolist(),initial_sim_deg=act[0].tolist(),
    net_sim_deg=delta[-1].tolist(),total_travel_deg=abs(inc).sum(0).tolist(),
    source_ee_dxyz_mm=(rel[-1,1:4]-rel[0,1:4]).tolist(),source_y_span_mm=np.ptp(rel[:,2]),
    target_start_mm=t[0,2:5].tolist(),target_dxyz_mm=(t[-1,2:5]-t[0,2:5]).tolist(),
    sim_dxyz_mm=(t[-1,5:8]-t[0,5:8]).tolist(),tracking_peak_mm=t[:,8].max(),
    tracking_rmse_mm=np.sqrt(np.mean(t[:,8]**2)),contact_steps_including_settle=contacts,
    seconds_per_interval=steps*dt,model_version=mj.__version__,note='XZ transfer only. No cube. ID6 is a simulated hinge angle, not LeRobot points.')
(out/'summary.json').write_text(json.dumps(stats,indent=2,allow_nan=False))
print(json.dumps(stats,indent=2),flush=True)
csv('source_angles.csv',np.c_[t[::5,:2],cmd[::5],act[::5],delta[::5]],'frame,time_s,'+','.join(f'ID{i}_{tag}_deg' for tag in ['target','sim','sim_from_start'] for i in range(1,7)))
from functools import lru_cache
@lru_cache(None)
def font(sz):
    try: return ImageFont.truetype('DejaVuSans.ttf',sz)
    except OSError: return ImageFont.load_default()
white='#f4f8ff'; mint='#60dec6'; dim='#a9bed6'
def label(draw,x,y,text,size=19,col=white):
    draw.text((x,y),text,font=font(size),fill=col)
import shutil
ffmpeg=shutil.which('ffmpeg')
if not ffmpeg:
    import imageio_ffmpeg
    ffmpeg=imageio_ffmpeg.get_ffmpeg_exe()
def video(name,w,h):
    return sp.Popen([ffmpeg,'-y','-v','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{w}x{h}','-r',str(5/(steps*dt)),'-i','-','-c:v','libx264','-threads','2','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(out/name)],stdin=sp.PIPE)
m.vis.global_.offwidth=720
m.vis.global_.offheight=720
cam=mj.MjvCamera()
mj.mjv_defaultCamera(cam)
cam.lookat[:]=[.12,0,.15]
cam.distance=.84
with mj.Renderer(m,height=720,width=720) as renderer:
    def render(az,el):
        cam.azimuth,cam.elevation=az,el
        renderer.update_scene(d,camera=cam)
        return Image.fromarray(renderer.render().copy())
    vids=[video('retarget_full.mp4',1120,720),video('comparison_full.mp4',1440,720)]
    try:
        for k,row in enumerate(t):
            d.qpos[:]=row[15:21]
            d.ctrl[:]=row[9:15]
            d.qvel[:]=0
            mj.mj_forward(m,d)
            if not k:
                for view,az,el in [('front',180,-12),('side',90,-10),('top',90,-89)]:
                    render(az,el).save(out/f'initial_{view}.png')
            scene=render(132,-20)
            panel=Image.new('RGB',(1120,720),'#102135')
            panel.paste(scene,(0,0))
            dr=ImageDraw.Draw(panel)
            label(dr,744,28,'SO-101   /   STEP 03',27)
            label(dr,744,77,f'Frame {row[0]:.1f}     {row[1]:.2f} s     x{scale:g}',20,mint)
            label(dr,744,135,'Joint       Start        Now        Change',17,dim)
            for j in range(6):
                y=184+49*j
                label(dr,744,y,f'ID{j+1}',19,dim)
                for x,num in zip([806,897,992],[act[0,j],act[k,j],delta[k,j]]):
                    label(dr,x,y,f'{num:+.2f}',17,mint if x==992 else white)
            label(dr,744,490,'Simulated angles in degrees',17,dim)
            label(dr,744,550,f'Z from F0   {row[7]-t[0,7]:+.2f} mm',24)
            label(dr,744,597,f'XYZ error   {row[8]:.2f} mm',21,mint)
            label(dr,744,662,'No cube  /  Fixed jaw target',18,dim)
            both=Image.new('RGB',(1440,720),'#081520')
            dr=ImageDraw.Draw(both)
            j=k//5
            if not ok: label(dr,16,18,'PREVIEW / IK limits',17,'#ffa959')
            phase='INITIAL' if j==0 else 'APPROACH' if j<o else 'MPC START' if j==o else 'LIFT'
            label(dr,16,64,'Expert prefix' if j<o else 'LeWM  /  XZ MPC',24)
            label(dr,16,153,phase,18,mint)
            ImageDraw.Draw(panel).rectangle((0,0,719,40),fill='#102135')
            label(ImageDraw.Draw(panel),16,8,f'{phase}   |   SO-101   |   Source F{j:02d}',19)
            both.paste(panel,(320,0))
            label(dr,16,116,f'Source frame {j}',18,mint)
            both.paste(Image.fromarray(frames[j]).resize((320,320)),(0,190))
            label(dr,16,552,'Source Z from F0',18,dim)
            label(dr,16,588,f'{rel[j,3]-rel[0,3]:+.2f} mm',28)
            label(dr,16,663,'STEP 02  /  UR5e',17,dim)
            if not k: both.save(out/'initial.png')
            if not k: panel.save(out/'initial_pose.png')
            if k==0: print('Rendering full sequence',len(t),flush=True)
            if k==o*5: both.save(out/'branch.png')
            if k==len(t)-1: both.save(out/'final.png')
            for enc,im in zip(vids,[panel,both]):
                enc.stdin.write(im.tobytes())
    finally:
        for enc in vids: enc.stdin.close()
        codes=[enc.wait() for enc in vids]
        if any(codes): raise RuntimeError(codes)
print('STEP 03 COMPLETE | SIM ONLY',out)
