"""Plot preserved ground-truth measurements with explicit units."""
from pathlib import Path
import csv,argparse,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument('trial');p.add_argument('--guide');args=p.parse_args();root=Path(args.trial)
rows=list(csv.DictReader((root/'telemetry.csv').open()))
if 'state' in rows[0]:
 tracking=[float(r['t']) for r in rows if r['state']=='tracking']
 if tracking:rows=[r for r in rows if float(r['t'])>=tracking[0]]
 completed=[float(r['t']) for r in rows if r['state']=='complete']
 if completed:rows=[r for r in rows if float(r['t'])<=completed[0]+2]
 (root/'plot_window.json').write_text(json.dumps({'first_s':float(rows[0]['t']),'last_s':float(rows[-1]['t']),'selection':'First tracking state through completion plus 2s; original CSV preserved, no value filtering'},indent=2))
data={k:np.array([float(r[k]) for r in rows]) for k in ['t','x','y','z','u','v','r']};t=data['t']-data['t'][0]
plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.3,'figure.dpi':140,'savefig.dpi':220})
fig,axes=plt.subplots(3,2,figsize=(10,8),constrained_layout=True)
for ax,key,label in zip(axes.flat,['x','y','u','v','r','z'],['World x (m)','World y (m)','Body longitudinal speed u (m/s)','Body lateral speed v (m/s)','Yaw rate r (rad/s)','Base height z (m)']):
 ax.plot(t,data[key],lw=1.2);ax.set(xlabel='Simulation elapsed time (s)',ylabel=label)
 if key=='z' and np.ptp(data[key])<0.01:
  mid=float(np.mean(data[key]));ax.set_ylim(mid-0.05,mid+0.05)
fig.suptitle('Gazebo ground-truth odometry: unfiltered measurements');fig.savefig(root/'motion_curves.png');fig.savefig(root/'motion_curves.pdf');plt.close(fig)
fig,ax=plt.subplots(figsize=(7,6),constrained_layout=True);ax.plot(data['x'],data['y'],label='Ground truth');
if args.guide:
 reference=np.array(json.loads(Path(args.guide).read_text())['points_world']);ax.plot(reference[:,0],reference[:,1],'--',color='gray',label='Inspection marking')
ax.scatter(data['x'][0],data['y'][0],marker='o',label='Start');ax.scatter(data['x'][-1],data['y'][-1],marker='x',label='End');ax.set(xlabel='World x (m)',ylabel='World y (m)',aspect='equal');ax.legend();fig.savefig(root/'trajectory.png');plt.close(fig)
if 'line_y_m' in rows[0]:
 stats={'truth_return_distance_m':float(np.hypot(data['x'][-1]-data['x'][0],data['y'][-1]-data['y'][0])),'truth_distance_travelled_m':float(np.hypot(np.diff(data['x']),np.diff(data['y'])).sum()),'source':'ground_truth/odom for independent evaluation only'}
 complete=next((r for r in rows if r['state']=='complete'),None)
 if complete:stats['truth_return_at_completion_m']=float(np.hypot(float(complete['x'])-data['x'][0],float(complete['y'])-data['y'][0]))
 if args.guide:
  reference=np.array(json.loads(Path(args.guide).read_text())['points_world']);a=reference;b=np.roll(reference,-1,axis=0);segment=b-a;length2=np.sum(segment**2,axis=1);position=np.column_stack([data['x'],data['y']]);error=[]
  for block in np.array_split(position,max(1,len(position)//256)):
   delta=block[:,None,:]-a[None,:,:];fraction=np.clip(np.sum(delta*segment[None,:,:],axis=2)/np.maximum(length2,1e-12),0,1);residual=delta-fraction[:,:,None]*segment[None,:,:];distance=np.linalg.norm(residual,axis=2);index=np.argmin(distance,axis=1);cross=segment[index,0]*residual[np.arange(len(block)),index,1]-segment[index,1]*residual[np.arange(len(block)),index,0];error.extend(distance[np.arange(len(block)),index]*np.sign(cross))
  error=np.array(error);active=np.array([r['state']=='tracking' for r in rows]);measured=error[active] if active.any() else error;stats.update(cross_track_rmse_m=float(np.sqrt(np.mean(measured**2))),cross_track_max_abs_m=float(np.max(abs(measured))),guide=str(Path(args.guide)))
  fig,ax=plt.subplots(figsize=(9,3),constrained_layout=True);ax.plot(t,error);ax.set(xlabel='Simulation elapsed time (s)',ylabel='Signed guide tracking error (m)');fig.savefig(root/'tracking_error.png');fig.savefig(root/'tracking_error.pdf');plt.close(fig)
 (root/'evaluation.json').write_text(json.dumps(stats,indent=2))
