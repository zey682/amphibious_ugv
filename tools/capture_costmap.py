import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
rclpy.init();n=Node('costmap_capture');out=Path('/evidence/08_视觉闭环/数据/视觉开启01');done=False
def receive(m):
 global done
 a=np.array(m.data).reshape(m.info.height,m.info.width);np.save(out/'global_costmap.npy',a);meta={'origin_x':m.info.origin.position.x,'origin_y':m.info.origin.position.y,'resolution':m.info.resolution,'width':m.info.width,'height':m.info.height};(out/'costmap_metadata.json').write_text(json.dumps(meta,indent=2));fig,ax=plt.subplots(figsize=(8,8));ax.imshow(a,origin='lower',extent=[meta['origin_x'],meta['origin_x']+m.info.width*m.info.resolution,meta['origin_y'],meta['origin_y']+m.info.height*m.info.resolution]);ax.scatter([0,3.68,1.93],[0,2.44,.55],c=['white','red','orange']);ax.set(xlabel='map x (m)',ylabel='map y (m)');fig.savefig(out/'global_costmap.png');done=True
n.create_subscription(OccupancyGrid,'/global_costmap/costmap',receive,10)
while not done:rclpy.spin_once(n,timeout_sec=.1)
n.destroy_node();rclpy.shutdown()
