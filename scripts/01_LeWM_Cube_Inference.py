"""LeWM Cube Y=0. Save all actions and trajectories for STEP02 replay."""
import os,sys,json,runpy,argparse,time,gc
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
sys.path.insert(0,str(ROOT))

def window(z,hist,origin):
    first=5*(hist-1)
    if len(z)<first+26: raise ValueError('Short episode')
    if origin is None:
        ix=np.flatnonzero(z[first:]-z[0]>.01)
        origin=max(first,min(len(z)-26,first+int(ix[0])-13)) if len(ix) else first+int(np.argmax(z[first+25:]-z[first:-25]))
    if origin<first or origin+25>=len(z): raise ValueError('Invalid origin')
    return origin,origin+25

def search(history,past,goal,H,forward,n,iters,seed,mu,sd):
    rng=np.random.default_rng(seed)
    mean=np.zeros((H,25),'f')
    std=np.ones_like(mean)
    best=np.inf
    lo,hi=[np.tile((v-mu)/sd,5) for v in (-1,1)]
    for _ in range(iters):
        plans=np.clip(rng.normal(mean,std,(n,H,25)),lo,hi).astype('f')
        # Search X and Z only. Lock lateral and yaw commands in prediction and replay.
        for k in (1,3): plans[:,:,k::5]=-mu[k]/sd[k]
        plans[:, :, 4::5] = (1.0 - mu[4]) / sd[4]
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

def main():
    p=argparse.ArgumentParser()
    for name,val in [('episode',109),('seed',42),('origin',24),('samples',512),('iterations',12),('batch',128)]:
        p.add_argument('--'+name,type=int,default=val)
    p.add_argument('--gl',choices=['egl','osmesa'],default='egl')
    p.add_argument('--device',choices=['cpu','cuda'],default='cuda')
    p.add_argument('--jaw-bodies',nargs=2,help='Optional MuJoCo left and right fingertip body names')
    args=p.parse_args()
    if min(args.batch,args.iterations)<1 or args.samples<8: p.error('Invalid search parameters')
    os.environ['MUJOCO_GL']=os.environ['PYOPENGL_PLATFORM']=args.gl
    import torch,h5py,hdf5plugin
    from stable_worldmodel.envs.ogbench.cube_env import CubeEnv
    dev=args.device
    model,cfg=runpy.run_path(str(HERE/'LeWM_Model.py'))['load_model'](dev)
    hist=int(cfg['predictor']['num_frames'])
    with h5py.File(ROOT/'datasets/cube_single_expert.h5','r') as f:
        ep=args.episode
        i=int(np.asarray(f['ep_offset'][ep]).item())
        n=int(np.asarray(f['ep_len'][ep]).item())
        if n<26+5*(hist-1): raise ValueError('episode too short')
        o,g=window(np.zeros(n),hist,min(n-26,args.origin))
        if o<20: raise ValueError('Select an episode with a longer approach')
        init=np.r_[f['qpos'][i],f['qvel'][i]].astype(float)
        u=f['action'][i:i+g].astype('f')
        marker=np.asarray(f['privileged_target_block_pos'][i+o]).reshape(3).copy()
        marker[1]=0.
        yaw=0.
        all_a=f['action'][:]
        valid=all_a[np.isfinite(all_a).all(1)]
        mu=valid.mean(0,dtype='d').astype('f')
        sd=valid.std(0,dtype='d',ddof=1).astype('f')
        if not (sd>0).all() or not np.isfinite(u).all(): raise ValueError('Invalid actions')
    print('History',hist,'branch',o,'goal',g,'action stats',mu,sd)
    out=ROOT/'results/step01'/f'ep{args.episode:05d}_{o}_{g}_seed{args.seed}_{time.time_ns()}'
    out.mkdir(parents=True,exist_ok=True)
    @torch.inference_mode()
    def encode(img):
        if img.shape!=(224,224,3) or img.dtype!=np.uint8: raise ValueError((img.shape,img.dtype))
        x=torch.tensor(img.copy(),device=dev,dtype=torch.float32)/255
        x=(x-x.new_tensor([.485,.456,.406]))/x.new_tensor([.229,.224,.225])
        return model.encode({'pixels':x.permute(2,0,1)[None,None].contiguous()})['emb'][0,0].cpu().numpy()
    @torch.inference_mode()
    def forward(ctx,acts):
        parts=[]
        for k in range(0,len(ctx),args.batch):
            x=torch.from_numpy(ctx[k:k+args.batch]).to(dev)
            a=model.action_encoder(torch.from_numpy(acts[k:k+args.batch]).to(dev))
            parts.append(model.predict(x,a)[:,-1].cpu().numpy())
        return np.concatenate(parts)
    import mujoco
    env=CubeEnv(env_type='single',ob_type='states',height=224,width=224)
    def observe():
        info=env.compute_ob_info()
        return np.concatenate([np.asarray(info[k]).reshape(-1) for k in
            ['proprio/effector_pos','proprio/effector_yaw','proprio/gripper_opening',
             'privileged/block_0_pos','privileged/block_0_quat']])
    # Identify fingertip bodies in the installed model, not via an assumed wrist zero.
    env.reset(seed=42,options={'state':init.copy()})
    m=env._model
    free=np.flatnonzero(m.jnt_type==mujoco.mjtJoint.mjJNT_FREE)
    if len(free)!=1: raise ValueError('Expected one free cube joint')
    adr=int(m.jnt_qposadr[free[0]])
    original=init[adr:adr+3].copy()
    init[adr+1]=0.
    init[adr+3:adr+7]=[1,0,0,0]
    names=[m.body(k).name for k in range(m.nbody)]
    if args.jaw_bodies:
        pair=[names.index(k) for k in args.jaw_bodies]
    else:
        pairs=[]
        for a,name in enumerate(names):
            lower=name.lower()
            if 'left' not in lower: continue
            for b,other in enumerate(names):
                if other.lower()!=lower.replace('left','right'): continue
                priority=next((j for j,w in enumerate(('pad','fingertip','finger_tip','finger','follower','coupler','knuckle','driver')) if w in lower),8)
                if priority<8: pairs.append((priority,a,b))
        if not pairs: raise ValueError('Specify --jaw-bodies NAME NAME from '+str(names))
        pair=list(min(pairs)[1:])
    print('Jaw pair', [names[k] for k in pair], 'Cube XYZ m',init[adr:adr+3])
    def wrap(angle):
        return (angle+np.pi/2)%np.pi-np.pi/2
    def jaw():
        x,y,_=env._data.xpos[pair[0]]-env._data.xpos[pair[1]]
        if np.hypot(x,y)<.005: raise ValueError('Invalid jaw pair')
        return wrap(np.arctan2(y,x)-np.pi/2)
    # Measure local yaw-command sign above the table. Reset before both rollouts.
    env.reset(seed=42,options={'state':init.copy()})
    before=jaw()
    for _ in range(3): env.step(np.array([0,0,0,.5,0],dtype='f'))
    gain=wrap(jaw()-before)/1.5
    if abs(gain)<.005: raise ValueError('No measurable jaw rotation')
    print('Yaw response',gain,'rad/action')
    angles={}
    logs=[];views={};states={}
    try:
        for name in ['expert','mpc']:
            env.reset(seed=42,options={'state':init.copy()})
            if np.isfinite(marker).all() and np.isfinite(yaw):
                env.set_target_pos(0,marker,np.array([np.cos(yaw/2),0.,0.,np.sin(yaw/2)]))
            elif name=='expert':
                saved_marker=env._data.mocap_pos.copy(),env._data.mocap_quat.copy()
            else:
                env._data.mocap_pos[:],env._data.mocap_quat[:]=saved_marker
            mujoco.mj_forward(env._model,env._data)
            angles[name]=[]
            seq=[];imgs=[];executed=[];emb=[]
            for t in range(g+1):
                seq.append(observe())
                angles[name].append(float(np.rad2deg(jaw())))
                if t==0 and (abs(seq[-1][6])>1e-6 or abs(seq[-1][8])<.99999):
                    raise ValueError('Cube reset mismatch')
                if t==o:
                    print(name,'branch jaw deviation deg',angles[name][-1],'cube m',seq[-1][5:8])
                if t>=o or (name=='mpc' and t>=o-5*(hist-1) and (o-t)%5==0):
                    img=env.render().copy()
                    if t>=o: imgs.append(img)
                    if name=='mpc' and (t-o)%5==0: emb.append(encode(img))
                if t==g: break
                if t<o or name=='expert': act=u[t].copy()
                else:
                    j=(t-o)//5
                    if (t-o)%5==0:
                        past=((np.asarray(executed[t-5*(hist-1):],dtype='f').reshape(-1,5)-mu)/sd).reshape(hist-1,25)
                        start=time.perf_counter()
                        block,cost=search(np.stack(emb[-hist:]),past,goals[j:],5-j,forward,args.samples,args.iterations,args.seed+j,mu,sd)
                        logs.append(dict(frame=t,horizon=5-j,mean_predicted_waypoint_mse=cost,seconds=time.perf_counter()-start))
                        print(logs[-1],flush=True)
                    act=block[(t-o)%5].copy()
                    act[4] = 1.0
                if t<o:
                    # Reuse expert approach, change wrist yaw only.
                    act[3]=np.clip(-.55*jaw()/gain,-.85,.85)
                else:
                    act[1]=act[3]=0.
                executed.append(act.copy())
                env.step(act)
            if name=='expert':
                goals=np.stack([encode(imgs[k]) for k in range(5,26,5)])
                goal=goals[-1]
                np.savetxt(out/'expert_actions.csv',np.column_stack([np.arange(g),executed]),delimiter=',',
                    header='frame,dx,dy,dz,dyaw,gripper',comments='')
            if name=='mpc':
                np.savetxt(out/'all_actions.csv',np.column_stack([np.arange(g),executed]),delimiter=',',
                    header='frame,dx,dy,dz,dyaw,gripper',comments='')
            views[name]=imgs
            states[name]=np.asarray(seq)
            np.savetxt(out/(name+'_trajectory.csv'),np.column_stack([np.arange(g+1),states[name]]),delimiter=',',
                header='frame,ee_x,ee_y,ee_z,yaw_rad,opening,cube_x,cube_y,cube_z,qw,qx,qy,qz',comments='')
            if name=='mpc':
                np.savetxt(out/'mpc_actions.csv',np.column_stack([np.arange(o,g),executed[o:]]),delimiter=',',header='frame,dx,dy,dz,dyaw,gripper',comments='')
    finally:
        env.close()
        del env
        gc.collect()
    if not np.allclose(states['expert'][o],states['mpc'][o],atol=1e-5): raise ValueError('Branch mismatch')
    ref=states['expert'][g]
    summary=dict(goal_source='adapted reference image every 5 frames, fixed marker',settings=vars(args),origin=o,goal=g,plans=logs)
    for name,y in states.items():
        summary[name]=dict(cube_rise_mm=float(1000*(y[o:,7].max()-y[o,7])),
           cube_final_error_mm=float(1000*np.linalg.norm(y[-1,5:8]-ref[5:8])),
           ee_final_error_mm=float(1000*np.linalg.norm(y[-1,:3]-ref[:3])),
           latent_goal_mse=float(np.mean((encode(views[name][-1])-goal)**2)))
    y=states['mpc']
    if abs(y[0,6])>1e-6: raise ValueError('Unexpected initial Y')
    summary.update(original_cube_m=original.tolist(),initial_cube_m=y[0,5:8].tolist(),
                   branch_cube_m=y[o,5:8].tolist(),gripper_command=1.0,
                   final_rise_mm=float(1000*(y[g,7]-y[o,7])))
    np.savetxt(out/'relative_ee_mm.csv',np.column_stack([np.arange(o,g+1),
        1000*(y[o:,:3]-y[o,:3]),np.unwrap(y[o:,3])-y[o,3],y[o:,4]]),
        delimiter=',',header='frame,dx_mm,dy_mm,dz_mm,dyaw_rad,opening',comments='')
    summary.update(method='Yaw-aligned expert prefix + LeWM XZ MPC, fixed close',
                   jaw_bodies=[names[pair[0]],names[pair[1]]],
                   branch_jaw_error_deg=angles['mpc'][o],
                   max_jaw_error_deg=float(np.max(np.abs(angles['mpc'][o:]))),
                   reference_final_lift_mm=float(1000*(ref[7]-states['expert'][o,7])))
    def orientation(v):
        w,x,y,z=v[:,8:12].T
        return np.rad2deg(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    np.savetxt(out/'alignment.csv',np.column_stack([np.arange(g+1),angles['expert'],angles['mpc'],
        orientation(states['expert']),orientation(states['mpc'])]),delimiter=',',
        header='frame,ref_jaw_err_deg,mpc_jaw_err_deg,ref_cube_yaw_deg,mpc_cube_yaw_deg',comments='')
    print('Jaw deviation deg',summary['branch_jaw_error_deg'],'Final lift mm',summary['final_rise_mm'])
    if summary['reference_final_lift_mm']<10: print('REVIEW: reference did not sustain lift')
    if summary['max_jaw_error_deg']>5: print('REVIEW: jaw direction deviates over 5 degrees')
    diag=[]
    for t in range(o,g+1):
        for name,y in states.items():
            v=y[t]
            diag.append([t,name,1000*np.linalg.norm(v[:2]-v[5:7]),1000*(v[2]-v[7]),v[4],1000*(v[7]-y[o,7])])
    import csv
    with (out/'diagnostics.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['frame','method','ee_cube_xy_mm','ee_minus_cube_z_mm','gripper_reading','cube_rise_mm'])
        writer.writerows(diag)
    for j,log in enumerate(logs):
        k=(j+1)*5
        log['observed_waypoint_mse']=float(np.mean((encode(views['mpc'][k])-goals[j])**2))
        log['ee_error_mm']=float(1000*np.linalg.norm(states['mpc'][o+k,:3]-states['expert'][o+k,:3]))
    np.savetxt(out/'relative_full.csv', np.column_stack([np.arange(g+1),
        1000*(y[:,:3]-y[o,:3]),np.unwrap(y[:,3])-y[o,3],y[:,4]]),
        delimiter=',',header='frame,dx_mm,dy_mm,dz_mm,dyaw_rad,opening',comments='')
    np.savez(out/'replay_inputs.npz',initial_state=init,marker=marker,env_seed=42,
             action_mean=mu,action_std=sd)
    summary.update(frame_count=g+1,action_count=g,env_seed=42)
    txt=json.dumps(summary,indent=2,allow_nan=False)
    (out/'summary.json').write_text(txt);print(txt)
    print('STEP01 Y0 COMPLETE',out)

if __name__=='__main__':
    main()
