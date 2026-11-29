from pathlib import Path
import json,argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
p=argparse.ArgumentParser();p.add_argument('input',nargs='?',default='/evidence/05_场景与传感器/数据/正式配置01');a=p.parse_args();root=Path(a.input);fig,axs=plt.subplots(2,4,figsize=(12,5),constrained_layout=True)
for i,ax in enumerate(axs.flat):ax.imshow(Image.open(root/f'rgb_{i}_image.png'));ax.set_title(f'RGB {i}: yaw {i*45} deg');ax.axis('off')
fig.savefig(root/'rgb_coverage.png',dpi=180);plt.close(fig)
fig,axs=plt.subplots(1,2,figsize=(10,4),constrained_layout=True)
for name,ax in zip(['front','rear'],axs):
 d=np.load(root/f'depth_{name}_depth.npy');im=ax.imshow(d,vmin=0,vmax=12,cmap='viridis');ax.set_title(f'{name} registered depth');ax.set(xlabel='Pixel u',ylabel='Pixel v');fig.colorbar(im,ax=ax,label='Depth (m)')
fig.savefig(root/'depth_ranges.png',dpi=180);plt.close(fig)
meta=json.loads((root/'sensor_validation.json').read_text())['topics']['/lidar/points'];raw=(root/'lidar_first_frame.bin').read_bytes();dt=np.dtype({'names':['x','y','z','ring'],'formats':['<f4','<f4','<f4','<u2'],'offsets':[0,4,8,24],'itemsize':meta['point_step']});a=np.frombuffer(raw,dt);mask=np.isfinite(a['x'])&np.isfinite(a['y'])&np.isfinite(a['z']);pts=a[mask][::8]
fig=plt.figure(figsize=(9,6));ax=fig.add_subplot(projection='3d');sc=ax.scatter(pts['x'],pts['y'],pts['z'],c=pts['ring'],s=1,cmap='turbo');ax.set(xlabel='Lidar x (m)',ylabel='Lidar y (m)',zlabel='Lidar z (m)',title='Received 360 x 128 point cloud (display stride 8)');fig.colorbar(sc,ax=ax,label='Ring index');fig.savefig(root/'lidar_128.png',dpi=180)
(root/'ring_validation.json').write_text(json.dumps({'unique_rings':int(len(np.unique(a['ring']))),'minimum_ring':int(a['ring'].min()),'maximum_ring':int(a['ring'].max()),'points':len(a),'finite_points':int(mask.sum())},indent=2))
