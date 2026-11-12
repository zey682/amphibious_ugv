from pathlib import Path
import json, hashlib
import numpy as np
import trimesh
root=Path(__file__).resolve().parents[1]
source=root/'third_party/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1/meshes'
out=root/'src/amphibious_description/meshes'
result=[]
for filename,name,rotate in [('Titan_Visual.dae','chassis',False),('Track_Assembly.STL','track',True)]:
 mesh=trimesh.load(str(source/filename),force='mesh')
 if rotate:
  matrix=trimesh.transformations.euler_matrix(np.pi/2,0,-np.pi/2)
  mesh.apply_transform(matrix)
 bounds=mesh.bounds.copy();extent=mesh.extents.copy();center=mesh.bounds.mean(axis=0)
 mesh.vertices=(mesh.vertices-center)/extent
 mesh.export(str(out/(name+'.stl')))
 result.append({'source':filename,'triangles':len(mesh.faces),'original_oriented_bounds':bounds.tolist(),'normalization_center':center.tolist(),'normalization_extent':extent.tolist(),'output':name+'.stl','sha256':hashlib.sha256((out/(name+'.stl')).read_bytes()).hexdigest()})
(root/'docs/mesh_processing.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
