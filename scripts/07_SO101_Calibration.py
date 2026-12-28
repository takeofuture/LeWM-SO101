"""Offline ID6 calibration. Run from the repository. No robot access."""
from pathlib import Path
import numpy as np
import csv,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parents[1]
out=root/'examples/step07'
def save(name,header,rows):
    with (out/name).open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(header.split())
        w.writerows(rows)
with (out/'measurements.csv').open() as f:
    raw=list(csv.DictReader(f))
curves={}
for direction in ('opening','closing'):
    rows=[r for r in raw if r['direction']==direction and r['notes']=='measured']
    xy=np.array([[float(r['point_readback']),float(r['tip_gap_mm'])] for r in rows])
    save(direction+'.csv','point_readback tip_gap_mm',xy)
    if direction=='closing': xy=xy[::-1]
    if not np.all(np.diff(xy,axis=0)>0): raise ValueError(direction)
    curves[direction]=xy.T
(a,b),(c,d)=curves.values()
p=np.unique(np.r_[a,c])
p=p[(p>=max(a.min(),c.min()))&(p<=min(a.max(),c.max()))]
u=np.interp(p,a,b)
v=np.interp(p,c,d)
diff=v-u
save('direction_gap.csv','point opening_mm closing_mm closing_minus_opening_mm',np.c_[p,u,v,diff].round(5))
def inverse(mm):
    return [round(float(np.interp(mm,y,x)),4) if y.min()<=mm<=y.max() else '' for x,y in curves.values()]
phases=dict(INITIAL=70.622,OPEN=99.304,APPROACH=99.287,DESCEND=99.287,CLOSE=55.341,GRIP=54.726,LIFT=51.769,HOLD=51.662)
f=root/'examples/step06/phases.csv'
if f.exists():
    with f.open() as stream: phases={r['phase']:float(r['tip_gap_mm']) for r in csv.DictReader(stream)}
save('phase_reference.csv','phase sim_tip_mm opening_point closing_point',[[k,m,*inverse(m)] for k,m in phases.items()])
save('lookup.csv','tip_gap_mm opening_point closing_point',[[m,*inverse(m)] for m in range(4,131)])
k=root/'examples/step06/keyframe_gaps.csv'
if k.exists():
    with k.open() as stream:
        frames=list(csv.DictReader(stream))
    save('keyframe_reference.csv','time_s phase sim_tip_mm opening_point closing_point',[[r['time_s'],r['phase'],r['sim_tip_gap_mm'],*inverse(float(r['sim_tip_gap_mm']))] for r in frames])
summary=dict(measured_counts=[len(a),len(c)],point_range=[p.min(),p.max()],nodes=len(p),mean_abs_mm=abs(diff).mean(),peak_abs_mm=abs(diff).max(),at_50mm_open_close=inverse(50),note='Linear interpolation at union of measured points in shared range. One unloaded sweep per direction. Excludes estimates and manual closure. Not grasp commands.')
(out/'summary.json').write_text(json.dumps(summary,indent=2))
print(summary)
fig,(ax,ax2)=plt.subplots(2,1,figsize=(10,7),height_ratios=[2.3,1],layout='constrained')
for axis in (ax,ax2):
    axis.grid(alpha=.2)
    axis.spines[['top','right']].set_visible(False)
    axis.set_xlim(0,81)
ax.plot(a,b,'o-',color='#007970',label='Opening',ms=5)
ax.plot(c,d,'s--',color='#cc5621',label='Closing',ms=5,mfc='white')
ax.axhline(50,color='gray',ls=':')
ax.text(62,53,'50 mm cube',color='#555555')
ax.set_ylabel('Tip gap (mm)')
ax.legend(frameon=False)
ax.set_title('SO-101   /   STEP 07     Unloaded gripper calibration',loc='left',weight='bold')
ax2.axhline(0,color='grey',lw=1)
ax2.plot(p,diff,'o-',color='#41588d',ms=4)
ax2.set_ylabel('Gap difference (mm)')
ax2.set_xlabel('ID6 position readback (points)')
ax2.set_title('Closing minus opening at matched positions  |  linear interpolation',loc='left',fontsize=11)
fig.savefig(out/'calibration.png',dpi=165)
