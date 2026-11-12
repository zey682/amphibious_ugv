from pathlib import Path
import yaml
p=Path('/work/src/amphibious_navigation/config/course.rviz');d=yaml.safe_load(p.read_text());v=d['Visualization Manager'];v['Displays']+=[{'Class':'rviz_default_plugins/Map','Name':'Vision costmap','Enabled':True,'Topic':{'Value':'/global_costmap/costmap','Reliability Policy':'Reliable'},'Alpha':.45,'Color Scheme':'costmap'},{'Class':'rviz_default_plugins/Path','Name':'Nav2 bypass plan','Enabled':True,'Topic':{'Value':'/plan'},'Color':'255; 0; 255','Line Style':'Lines','Line Width':.08}];p.with_name('vision.rviz').write_text(yaml.safe_dump(d))
