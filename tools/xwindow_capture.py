"""Capture one X11 window by its ID, avoiding a focus race with other GUI windows."""
import argparse,struct,subprocess,tempfile,json,time
from pathlib import Path
import numpy as np
from PIL import Image
p=argparse.ArgumentParser();p.add_argument('window_id');p.add_argument('output');a=p.parse_args();out=Path(a.output).resolve();out.parent.mkdir(parents=True,exist_ok=True)
with tempfile.TemporaryDirectory() as tmp:
 f=Path(tmp)/'window.xwd';subprocess.run(['xwd','-silent','-frame','-id',a.window_id,'-out',str(f)],check=True);data=f.read_bytes();h=struct.unpack('>25I',data[:100]);size,_,fmt,depth,width,height,_,order,_,_,_,bpp,stride,_,rm,gm,bm,_,_,colors,*_=h
 if fmt!=2 or bpp not in [24,32]:raise RuntimeError(f'Unsupported X11 pixel format {fmt}/{bpp}')
 offset=size+colors*12;raw=np.frombuffer(data[offset:offset+stride*height],np.uint8).reshape(height,stride)[:,:width*(bpp//8)].reshape(height,width,bpp//8).astype(np.uint32)
 pixels=sum(raw[:,:,i]<<(8*(i if order==0 else bpp//8-1-i)) for i in range(bpp//8))
 channels=[]
 for mask in [rm,gm,bm]:
  shift=(mask&-mask).bit_length()-1;maxval=mask>>shift;channels.append(((pixels&mask)>>shift)*255//maxval)
 Image.fromarray(np.stack(channels,axis=2).astype(np.uint8)).save(out)
print(out)
