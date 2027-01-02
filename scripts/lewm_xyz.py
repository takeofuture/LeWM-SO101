"""UR5e only. Based on STEP01, five simulator actions per predictor step."""
import os,sys,json,runpy,argparse,time
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
sys.path.insert(0,str(ROOT))
def search(history,past,goal,H,forward,n,iters,seed,mu,sd,grip):
    rng=np.random.default_rng(seed)
    mean=np.zeros((H,25),'f')
    std=np.ones_like(mean)
    best=np.inf
    lo,hi=[np.tile((v-mu)/sd,5) for v in (-1,1)]
    for _ in range(iters):
        plans=np.clip(rng.normal(mean,std,(n,H,25)),lo,hi).astype('f')
        # Optimize XYZ, with matched yaw and gripper schedule.
        for k in (3,): plans[:,:,k::5]=-mu[k]/sd[k]
        plans[:, :, 4::5] = (grip.reshape(H,5) - mu[4]) / sd[4]
        ctx=np.repeat(history[None],n,axis=0)
        a=np.concatenate([np.repeat(past[None],n,axis=0),plans],axis=1)
        losses=[]
        for j in range(H):
            pred=forward(ctx,np.ascontiguousarray(a[:,j:j+len(history)]))
            ctx=np.concatenate([ctx[:,1:],pred[:,None]],axis=1)
            losses.append(((pred-goal[j])**2).mean(1))
        cost=np.mean(losses,axis=0)
        if not np.isfinite(cost).all(): raise ValueError('Nonfinite cost')
        idx=np.argsort(cost)[:max(2,n//8)]
        if cost[idx[0]]<best:
            best=float(cost[idx[0]])
            winner=plans[idx[0]].copy()
        mean=plans[idx].mean(0)
        std=plans[idx].std(0).clip(min=.05)
    return np.clip(winner[0].reshape(5,5)*sd+mu,-1,1),best

def video_encoder():
    import shutil
    exe = shutil.which("ffmpeg")
    if not exe:
        try:
            import imageio_ffmpeg
            exe = imageio_ffmpeg.get_ffmpeg_exe()
        except (ImportError, RuntimeError) as e:
            raise RuntimeError("Install FFmpeg or run python -m pip install imageio-ffmpeg") from e
    return exe


def write_video(path, a, *tracks, stride=1):
    """Tracks contain (label, RGB frames, states). Keep raw model pixels unchanged."""
    import subprocess
    from PIL import Image, ImageDraw, ImageFont
    from functools import lru_cache
    @lru_cache(None)
    def font(size):
        for name in ('DejaVuSansMono.ttf', 'LiberationMono-Regular.ttf',
                     '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'):
            try:
                return ImageFont.truetype(name, size)
            except OSError:
                pass
        try:
            return ImageFont.load_default(size=size)
        except TypeError:
            return ImageFont.load_default()

    n = len(tracks[0][1])
    if not n or any(len(images) != n or len(states) != n for _, images, states in tracks):
        raise ValueError('Frame and state counts must match')
    width, height = 512 * len(tracks), 768
    tmp = path.with_suffix('.partial.mp4')
    cmd = [video_encoder(), '-loglevel', 'error', '-y', '-f', 'rawvideo',
           '-pix_fmt', 'rgb24', '-s', f'{width}x{height}', '-r', str(a.fps),
           '-i', 'pipe:0', '-an', '-c:v', 'libx264', '-threads', '2',
           '-preset', 'veryfast', '-crf', '18', '-pix_fmt', 'yuv420p',
           '-movflags', '+faststart', str(tmp)]
    goal = np.array(a.cube_goal)*1000
    try:
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            for i in range(n):
                canvas = Image.new('RGB', (width,height), '#101b2a')
                draw = ImageDraw.Draw(canvas)
                for col,(label,images,states) in enumerate(tracks):
                    x = col*512
                    color = '#60e1c6' if label=='REFERENCE' else '#ffc470'
                    def put(dx,y,s,size=18,ink='#ecf3fb'):
                        draw.text((x+dx,y),s,font=font(size),fill=ink)
                    put(16,13,'01'+a.case+' / '+label,21,color)
                    put(327,16,f'Frame {i*stride:03d}/{(n-1)*stride:03d}',18)
                    canvas.paste(Image.fromarray(images[i]).resize((480,480),Image.Resampling.LANCZOS),(x+16,52))
                    v = np.array(states[i][:6])*1000
                    dist = np.linalg.norm(v[3:6]-goal)
                    lift = v[5]-states[0][5]*1000
                    for k,(key,vec) in enumerate([('mm',('X','Y','Z')),('Tool',v[:3]),('Cube',v[3:]),('Goal',goal)]):
                        put(20,545+k*29,key,18,'#a5bdce')
                        for j,num in enumerate(vec):
                            put(112+j*127,545+k*29,f'{num:>8}' if k==0 else f'{num:8.1f}')
                    put(20,671,'Cube to goal',17,color)
                    put(273,671,'Lift from start',17,color)
                    put(20,697,f'{dist:.1f} mm',25)
                    put(273,697,f'{lift:+.1f} mm',25)
                    draw.rectangle((x+16,744,x+495,748),fill='#314156')
                    draw.rectangle((x+16,744,x+16+int(479*i/max(n-1,1)),748),fill=color)
                proc.stdin.write(canvas.tobytes())
            proc.stdin.close()
            if proc.wait():
                raise RuntimeError('FFmpeg failed: '+str(path))
        tmp.replace(path)
        print('Saved',path,flush=True)
    finally:
        tmp.unlink(missing_ok=True)

def options(case):
    p=argparse.ArgumentParser(description='UR5e Cube 01'+case+' (meters, center XYZ)')
    for key,n,group,default in [('robot-start',3,'AEF',[.35,0,.22]),('cube-start',2,'BEF',[.48,0]),
                                ('cube-goal',3,'CEF',[.48,0,.15]),('cube-size',1,'DEF',[.04])]:
        if case in group:p.add_argument('--'+key,nargs=n,type=float,default=default)
        else:p.set_defaults(**{key.replace('-','_'):default})
    for key,val in [('samples',512),('iterations',12),('batch',128),('seed',42),('horizon',5)]:
        p.add_argument('--'+key,type=int,default=val)
    p.add_argument('--device',choices=['cpu','cuda'],default='cuda')
    p.add_argument('--gl',choices=['egl','osmesa'],default='egl')
    p.add_argument('--reference-only',action='store_true')
    p.add_argument('--preview',action='store_true',help='Validate parameters only')
    p.add_argument('--fps',type=int,default=20,help='Video playback fps (20 = 0.05 s per step)')
    p.add_argument('--no-video',action='store_true',help='Use original sparse rendering without MP4')
    if case=='F':
        p.set_defaults(robot_start=[.28,-.15,.27],cube_start=[.50,-.03],
                       cube_goal=[.48,.05,.025],cube_size=[.05])
        p.add_argument('--lift-height',type=float,default=.15,help='Absolute transport Z in meters')
        p.add_argument('--return-home',action=argparse.BooleanOptionalAction,default=True)
    a=p.parse_args()
    if not 1<=a.fps<=120:p.error('fps must be 1..120')
    a.case=case
    a.cube_size=a.cube_size[0]
    a.cube_start.append(a.cube_size/2)
    if not .02<=a.cube_size<=.06:p.error('edge must be 0.02 to 0.06 m')
    if min(a.horizon,a.batch,a.iterations)<1 or a.samples<8 or a.seed<0:p.error('invalid planner settings')
    for x,y,z in (a.robot_start,a.cube_start,a.cube_goal):
        if not (.25<=x<=.6 and abs(y)<=.35 and .01<=z<=.35):p.error('outside workspace')
    if case=='F':
        if a.robot_start[2]<.12:p.error('start Z must be >= .12')
        if abs(a.cube_goal[2]-a.cube_size/2)>1e-6:p.error('placement Z must equal half the cube edge')
        if not .12<=a.lift_height<=.35:p.error('lift height must be .12 to .35 m')
        return a
    if a.robot_start[2]<.12 or a.cube_goal[2]<a.cube_size/2+.02:p.error('start Z >= .12 and airborne goal at least .02 above resting center')
    return a

def setup(a):
    import mujoco as mj
    from stable_worldmodel.envs.ogbench.cube_env import CubeEnv
    from ogbench.manipspace import lie
    env=CubeEnv(env_type='single',ob_type='states',height=224,width=224)
    env.reset(seed=a.seed,options={'variation':[], 'variation_values':{'cube.size':np.array([a.cube_size/2],dtype=np.float64)}})
    m,d=env._model,env._data
    if not all(np.allclose(m.geom(i).size,a.cube_size/2) for i in env._cube_geom_ids_list[0]):
        raise RuntimeError('size mismatch after MJCF compilation')
    T=lie.SE3.from_rotation_and_translation(env._effector_down_rotation,np.array(a.robot_start)) @ env._T_pa
    d.qpos[env._arm_joint_ids]=env._ik.solve(pos=T.translation(),quat=T.rotation().wxyz,curr_qpos=env._home_qpos)
    d.joint('object_joint_0').qpos[:]=[*a.cube_start,1.,0.,0.,0.]
    d.qvel[:]=0
    # Preserve E's visual target during pickup. Switch only after step 85.
    target=[*a.cube_goal[:2],a.lift_height] if a.case=='F' else a.cube_goal
    env.set_target_pos(0,np.array(target),np.array([1.,0.,0.,0.]))
    mj.mj_forward(m,d)
    return env

def state(env):
    i=env.compute_ob_info()
    return np.r_[i['proprio/effector_pos'],i['privileged/block_0_pos'],i['proprio/gripper_opening']].astype(float)

def placement_metrics(r,a):
    # State indices count completed actions. Check transport before release
    # so a cube left at its starting point cannot count as a successful pick.
    carry=np.r_[a.cube_goal[:2],a.lift_height]
    err=lambda x,y: np.linalg.norm(x-y,axis=-1)*1000
    hold=err(r[81:86,3:6],carry)
    end=err(r[-5:,3:6],a.cube_goal)
    home=err(r[-1,:3],r[0,:3])
    drift=err(r[-10:,3:6],r[-1,3:6]).max()
    # Geometric release proxy, not a force/contact sensor.
    checks=dict(lifted=r[55:86,5].max()-r[0,5]>=.05,
                transported=hold[-1]<=25 and r[55:86,5].min()>r[0,5]+.025,
                lowered=err(r[105,3:6],a.cube_goal)<=15,
                placed=end.max()<=15,
                released=(r[115,6]<.2 and r[-1,6]<.2 and
                          err(r[-1,:3],r[-1,3:6])>60),
                stable=drift<=3)
    if a.return_home:checks['returned']=home<=15
    return dict(success=all(checks.values()),checks={k:bool(v) for k,v in checks.items()},
                transport_error_mm=float(hold[-1]),transport_last5_max_mm=float(max(hold)),
                final_drift_mm=float(drift),home_error_mm=float(home))

def report(rows,a):
    r=np.array(rows)
    e=np.linalg.norm(r[:,3:6]-a.cube_goal,axis=1)*1000
    return dict(**(placement_metrics(r,a) if a.case=="F" else {}),final_error_mm=float(e[-1]),last5_max_error_mm=float(max(e[-5:])),
                within_15mm_last5=bool(max(e[-5:])<=15),peak_lift_mm=float(1000*(r[:,5].max()-r[0,5])),
                start=r[0].tolist(),final=r[-1].tolist())

def find_loader(folder):
    for name in ('LeWM_Model.py','00_LeWM_Model.py','lewm_cube_fallback.py'):
        path=folder/name
        if path.is_file():return path
    raise FileNotFoundError(f"No LeWM loader in {folder}")

def main(case):
    a=options(case)
    print(json.dumps(vars(a)),flush=True)
    if a.preview:return
    if not a.reference_only:
        loader=find_loader(HERE)
        print('LeWM loader:',loader,flush=True)
        files=['datasets/cube_single_expert.h5','checkpoints/hf_cube/config.json','checkpoints/hf_cube/weights.pt']
        missing=[f for f in files if not (ROOT/f).is_file() or (ROOT/f).stat().st_size==0]
        if missing:raise FileNotFoundError('Missing or empty under '+str(ROOT)+': '+', '.join(missing))
        load=runpy.run_path(str(loader))['load_model']
    if not a.no_video:video_encoder()
    os.environ['MUJOCO_GL']=os.environ['PYOPENGL_PLATFORM']=a.gl
    import mujoco as mj
    from PIL import Image
    np.random.seed(a.seed)
    out=ROOT/'results'/('step01'+case)/str(time.time_ns())
    out.mkdir(parents=True)
    print(out,flush=True)
    def save(name,obj):
        (out/name).write_text(json.dumps(obj,indent=2,allow_nan=False))
    save('config.json',vars(a))
    env=setup(a)
    m,d=env._model,env._data
    def set_target(xyz):
        env.set_target_pos(0,np.array(xyz),np.array([1.,0.,0.,0.]))
        mj.mj_forward(m,d)
    def step(u):
        env.step(np.asarray(u,dtype=np.float32))
        s=state(env)
        if not np.isfinite(s).all():raise RuntimeError('nonfinite state')
        return s
    def frame():return env.render().copy()
    def export(name,rows,actions,images):
        np.savetxt(out/(name+'_states.csv'),rows,delimiter=',',header='ee_x,ee_y,ee_z,cube_x,cube_y,cube_z,gripper',comments='')
        np.savetxt(out/(name+'_actions.csv'),actions,delimiter=',',header='dx,dy,dz,yaw,gripper',comments='')
        np.save(out/(name+'_images.npy'),images)
        Image.fromarray(np.concatenate(images[::2],axis=1)).save(out/(name+'.png'))
        stats=report(rows,a)
        save(name+'.json',stats)
        print(name,stats,flush=True)
        return stats
    try:
        # Stationary warm-up for predictor history, not part of the planned movement.
        idle=np.array([0,0,0,0,-1],dtype='f')
        warm=[frame()]; warm_u=[]
        for _ in range(8):
            for _ in range(5):
                u=idle.copy();u[:3]=np.clip((a.robot_start-state(env)[:3])*14,-.5,.5)
                step(u); warm_u.append(u)
            warm.append(frame())
        s=state(env)
        if np.linalg.norm(s[:3]-a.robot_start)>.006 or np.linalg.norm(s[3:6]-a.cube_start)>.003:
            raise RuntimeError(f'Start mismatch after settling: {s}')
        flag=mj.mjtState.mjSTATE_INTEGRATION
        snap=np.empty(mj.mj_stateSize(m,flag))
        mj.mj_getState(m,d,snap,flag)
        np.save(out/'initial_state.npy',snap)
        # Reference is generated in physics. No teleporting the cube to the goal.
        c=np.array(a.cube_start)
        g=np.array(a.cube_goal)
        if case=='F':g[2]=a.lift_height
        top=max(.15,g[2])
        touch=c.copy()
        touch[2]=max(.021,c[2])
        phases=[([*c[:2],.16],15,-1),(touch,15,-1),(touch,10,1),
                ([*c[:2],top],15,1),([*g[:2],top],15,1),(g,15,1)]
        if case=='F':
            top=a.lift_height
            phases[3:]=[([*c[:2],top],15,1),(g,15,1),(g,15,1)]
            names=['approach','descend','grasp','lift','carry','hold',
                   'lower','open','retreat']
            place=np.array(a.cube_goal)
            # Limit descent speed using intermediate reference waypoints.
            phases.extend([(g+(place-g)*i/15,1,1) for i in range(1,16)])
            phases.extend([(place,5,1),(place,10,-1),(g,15,-1)])
            if a.return_home:
                phases.append((a.robot_start,25,-1))
                names.append('home')
            phases.append((a.robot_start if a.return_home else g,10,-1))
            names.append('settle')
            ends=[15,30,40,55,70,85,105,115,130]+([155] if a.return_home else [])
            ends.append(ends[-1]+10)
            save('phases.json',dict(zip(names,ends)))
        rows=[s]; actions=[]; imgs=[warm[-1]]; ref_frames=imgs.copy()
        for pos,count,grip in phases:
            for _ in range(count):
                if case=='F' and len(actions)==85:set_target(a.cube_goal)
                u=np.r_[np.clip((pos-rows[-1][:3])*14,-.75,.75),0.,grip].astype('f')
                rows.append(step(u)); actions.append(u)
                if not a.no_video:ref_frames.append(frame())
                if len(actions)%5==0:imgs.append(frame() if a.no_video else ref_frames[-1])
        stats=export('reference',rows,actions,imgs)
        reference=('REFERENCE',ref_frames,rows)
        if not a.no_video:write_video(out/'reference.mp4',a,reference)
        if not stats['success' if case=='F' else 'within_15mm_last5']:
            raise RuntimeError('Reference failed checks. Inspect reference.json and reference.png before inference.')
        grip=np.array(actions,dtype='f')[:,4]
        if case=="F":set_target(g)
        mj.mj_setState(m,d,snap,flag)
        mj.mj_forward(m,d)
        if not np.allclose(state(env),s,atol=1e-5):raise RuntimeError('Restore mismatch')
        if a.reference_only:return
        import torch,h5py,hdf5plugin
        dev=a.device
        model,cfg=load(dev)
        model.eval()
        hist=int(cfg['predictor']['num_frames'])
        if not 1<=hist<=len(warm):raise ValueError('Unsupported history')
        with h5py.File(ROOT/'datasets/cube_single_expert.h5','r') as f:
            data=f['action'][:]
            valid=data[np.isfinite(data).all(1)]
            mu=valid.mean(0,dtype='d').astype('f')
            sd=valid.std(0,dtype='d',ddof=1).astype('f')
            if sd.shape!=(5,) or not (sd>0).all():raise ValueError('Invalid stats')
        @torch.inference_mode()
        def encode(img):
            if img.shape!=(224,224,3) or img.dtype!=np.uint8: raise ValueError((img.shape,img.dtype))
            x=torch.tensor(img.copy(),device=dev,dtype=torch.float32)/255
            x=(x-x.new_tensor([.485,.456,.406]))/x.new_tensor([.229,.224,.225])
            return model.encode({'pixels':x.permute(2,0,1)[None,None].contiguous()})['emb'][0,0].cpu().numpy()
        @torch.inference_mode()
        def forward(ctx,acts):
            parts=[]
            for k in range(0,len(ctx),a.batch):
                x=torch.from_numpy(ctx[k:k+a.batch]).to(dev)
                encoded=model.action_encoder(torch.from_numpy(acts[k:k+a.batch]).to(dev))
                parts.append(model.predict(x,encoded)[:,-1].cpu().numpy())
            return np.concatenate(parts)
        goals=np.stack([encode(im) for im in imgs[1:]])
        obs=[encode(im) for im in warm[-hist:]]
        history=warm_u.copy()
        traj=[state(env)]; executed=[]; images=[frame()]; logs=[]; mpc_frames=images.copy()
        for j in range(len(goals)):
            if case=='F' and j==17:set_target(a.cube_goal)
            remaining=17-j if case=='F' and j<17 else len(goals)-j
            h=min(a.horizon,remaining)
            past=((np.array(history,dtype='f').reshape(-1,5)-mu)/sd).reshape(-1,25)[-(hist-1):] if hist>1 else np.zeros((0,25),'f')
            block,cost=search(np.stack(obs[-hist:]),past,goals[j:j+h],h,forward,a.samples,a.iterations,a.seed+j,mu,sd,grip[5*j:5*(j+h)])
            block[:,3]=0
            block[:,4]=grip[5*j:5*j+5]
            for u in block:
                traj.append(step(u)); executed.append(u); history.append(u)
                if not a.no_video:mpc_frames.append(frame())
            images.append(frame() if a.no_video else mpc_frames[-1])
            obs.append(encode(images[-1]))
            logs.append(dict(block=j,horizon=h,predicted_cost=cost,observed_mse=float(np.mean((obs[-1]-goals[j])**2))))
            if case=='F':
                logs[-1]['phase']=next(name for name,end in zip(names,ends) if 5*j<end)
            print(logs[-1],flush=True)
        save('planning.json',logs)
        export('mpc',traj,executed,images)
        if not a.no_video:
            mpc=('LeWM MPC',mpc_frames,traj)
            write_video(out/'mpc.mp4',a,mpc)
            write_video(out/'comparison.mp4',a,reference,mpc)
    finally:
        if getattr(env,"_renderer",None) is not None:env._renderer.close()
        env.close()
