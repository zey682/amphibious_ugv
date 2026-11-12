import csv,argparse
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument('trial');a=p.parse_args();root=Path(a.trial);rows=list(csv.DictReader((root/'telemetry.csv').open()));col=lambda k:np.array([float(r[k]) for r in rows]);t=col('t')-col('t')[0]
fig,axes=plt.subplots(3,1,figsize=(9,8),sharex=True,constrained_layout=True)
axes[0].plot(t,col('buoyancy_n'),label='Integrated buoyancy');axes[0].axhline(110*9.81,color='black',ls='--',label='Vehicle weight');axes[0].set_ylabel('Force (N)');axes[0].legend()
axes[1].plot(t,col('submerged_fraction'));axes[1].set_ylabel('Submerged hull volume fraction')
axes[2].plot(t,col('z'),label='Base height');axes[2].plot(t,col('u'),label='Body longitudinal speed');axes[2].set(xlabel='Simulation elapsed time (s)',ylabel='Height (m) / speed (m/s)');axes[2].legend()
for ax in axes:ax.grid(alpha=.3)
fig.savefig(root/'water_transition.png',dpi=220);fig.savefig(root/'water_transition.pdf')
