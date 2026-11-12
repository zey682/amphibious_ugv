"""Plot preserved ground-truth measurements with explicit units."""
from pathlib import Path
import csv,argparse,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument('trial');args=p.parse_args();root=Path(args.trial)
rows=list(csv.DictReader((root/'telemetry.csv').open()))
if 'state' in rows[0]:
 completed=[float(r['t']) for r in rows if r['state']=='complete']
 if completed:rows=[r for r in rows if float(r['t'])<=completed[0]+2]
data={k:np.array([float(r[k]) for r in rows]) for k in ['t','x','y','z','u','v','r']};t=data['t']-data['t'][0]
plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.3,'figure.dpi':140,'savefig.dpi':220})
fig,axes=plt.subplots(3,2,figsize=(10,8),constrained_layout=True)
for ax,key,label in zip(axes.flat,['x','y','u','v','r','z'],['World x (m)','World y (m)','Body longitudinal speed u (m/s)','Body lateral speed v (m/s)','Yaw rate r (rad/s)','Base height z (m)']):
 ax.plot(t,data[key],lw=1.2);ax.set(xlabel='Simulation elapsed time (s)',ylabel=label)
fig.suptitle('Gazebo ground-truth odometry: unfiltered measurements');fig.savefig(root/'motion_curves.png');fig.savefig(root/'motion_curves.pdf');plt.close(fig)
fig,ax=plt.subplots(figsize=(7,6),constrained_layout=True);ax.plot(data['x'],data['y'],label='Ground truth');ax.scatter(data['x'][0],data['y'][0],marker='o',label='Start');ax.scatter(data['x'][-1],data['y'][-1],marker='x',label='End');ax.set(xlabel='World x (m)',ylabel='World y (m)',aspect='equal');ax.legend();fig.savefig(root/'trajectory.png');plt.close(fig)
if 'line_y_m' in rows[0]:
 err=np.hypot(data['x'],data['y'])-4;active=np.array([r['state']=='tracking' for r in rows]);measured=err[active] if active.any() else err;stats={'radial_error_rmse_m':float(np.sqrt(np.mean(measured**2))),'radial_error_max_abs_m':float(np.max(np.abs(measured))),'truth_return_distance_m':float(np.hypot(data['x'][-1]-data['x'][0],data['y'][-1]-data['y'][0])),'source':'ground_truth/odom; circle center (0,0), radius 4m; tracking rows only for radial error'}
 (root/'evaluation.json').write_text(json.dumps(stats,indent=2));fig,ax=plt.subplots(figsize=(9,3),constrained_layout=True);ax.plot(t,err);ax.set(xlabel='Simulation elapsed time (s)',ylabel='Radial tracking error (m)');fig.savefig(root/'tracking_error.png');plt.close(fig)
