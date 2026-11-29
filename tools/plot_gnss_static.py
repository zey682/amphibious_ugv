"""Plot the retained actual NavSat samples, centered on their sample mean."""
import argparse,json,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument('directory');a=p.parse_args();out=Path(a.directory)
d=json.loads((out/'gnss_samples.json').read_text());samples=np.asarray(d['fix'],dtype=float);t=samples[:,0]-samples[0,0]
lat=samples[:,1];lon=samples[:,2];alt=samples[:,3];north=np.deg2rad(lat-lat.mean())*6378137.;east=np.deg2rad(lon-lon.mean())*6378137.*math.cos(math.radians(float(lat.mean())));height=alt-alt.mean()
fig,axs=plt.subplots(1,2,figsize=(10,4),constrained_layout=True);sc=axs[0].scatter(east,north,c=t,s=12,cmap='viridis');axs[0].set(xlabel='East relative to sample mean (m)',ylabel='North relative to sample mean (m)',aspect='equal');fig.colorbar(sc,ax=axs[0],label='Elapsed message time (s)')
for values,label in [(east,'East'),(north,'North'),(height,'Height')]:axs[1].plot(t,values,label=label,lw=.9)
axs[1].set(xlabel='Elapsed message time (s)',ylabel='Deviation from sample mean (m)');axs[1].legend()
for ax in axs:ax.grid(alpha=.3)
fig.suptitle('Actual static simulated GNSS: sample scatter, not absolute-position accuracy');fig.savefig(out/'gnss_static_scatter.png',dpi=200);fig.savefig(out/'gnss_static_scatter.pdf')
print('Samples:',len(samples),'N/E/H standard deviations (m):',np.std(north),np.std(east),np.std(height))
