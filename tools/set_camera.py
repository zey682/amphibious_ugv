"""Point the live Gazebo camera at a world location."""
import argparse,math,subprocess
p=argparse.ArgumentParser();p.add_argument('position',nargs=3,type=float);p.add_argument('target',nargs=3,type=float);a=p.parse_args();x,y,z=a.position;tx,ty,tz=a.target
yaw=math.atan2(ty-y,tx-x);pitch=math.atan2(z-tz,math.hypot(tx-x,ty-y))
qx=-math.sin(pitch/2)*math.sin(yaw/2);qy=math.sin(pitch/2)*math.cos(yaw/2);qz=math.cos(pitch/2)*math.sin(yaw/2);qw=math.cos(pitch/2)*math.cos(yaw/2)
req=f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}}}'
subprocess.run(['gz','service','-s','/gui/move_to/pose','--reqtype','gz.msgs.GUICamera','--reptype','gz.msgs.Boolean','--timeout','3000','--req',req],check=True)
