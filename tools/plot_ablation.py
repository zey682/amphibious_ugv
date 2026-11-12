"""Compare paired runs in the simulator world frame."""
import csv,json,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path('/evidence/08_视觉闭环/数据');fig,ax=plt.subplots(figsize=(8,7),constrained_layout=True);summaries={}
for label,name in [('Vision enabled','视觉开启04'),('Vision disabled','视觉关闭01')]:
 rows=list(csv.DictReader((root/name/'telemetry.csv').open()));xy=np.array([[float(r['x']),float(r['y'])] for r in rows]);angle=np.array([float(r['yaw']) for r in rows]);d=np.array([2.,-3.464101615])-xy
 bx=np.cos(angle)*d[:,0]+np.sin(angle)*d[:,1];by=-np.sin(angle)*d[:,0]+np.cos(angle)*d[:,1]
 clearance=np.hypot(np.maximum(abs(bx)-.8,0),np.maximum(abs(by)-.59,0))-.23
 ax.plot(xy[:,0],xy[:,1],label=label,lw=2)
 summaries[name]={'final_xy_m':xy[-1].tolist(),'return_distance_m':float(np.linalg.norm(xy[-1]-xy[0])),'minimum_conservative_footprint_clearance_m':float(clearance.min()),'last_state':rows[-1]['state'],'travel_m':float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum())}
a=np.linspace(0,2*np.pi,300);ax.plot(4*np.cos(a),4*np.sin(a),'--',color='gray',label='Guide line');ax.add_patch(plt.Circle((2,-3.464101615),.23,color='orange',label='Cone collision radius'));ax.scatter([0],[-4],marker='s',c='black',label='Start');ax.set(xlabel='World x (m)',ylabel='World y (m)',aspect='equal');ax.legend();ax.grid(alpha=.3);fig.savefig(root/'vision_ablation.png',dpi=220);(root/'vision_ablation.json').write_text(json.dumps(summaries,indent=2))
