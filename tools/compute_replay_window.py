"""Match a measured simulation-header window to the bag's recording timestamps."""
import argparse,csv,json
from pathlib import Path
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
p=argparse.ArgumentParser();p.add_argument('bag');p.add_argument('csv');p.add_argument('output');a=p.parse_args();bag=Path(a.bag);rows=list(csv.DictReader(Path(a.csv).open()));start,end=float(rows[0]['t']),float(rows[-1]['t']);metadata=yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information'];first_record=metadata['starting_time']['nanoseconds_since_epoch'];r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));r.set_filter(rosbag2_py.StorageFilter(topics=['/ground_truth/odom']));matches=[]
while r.has_next():
 topic,data,record=r.read_next();m=deserialize_message(data,Odometry);t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 if start-1e-6<=t<=end+1e-6:matches.append((t,record))
if not matches:raise SystemExit('No recorded odometry matches the requested measured window')
first,last=matches[0],matches[-1];result={'csv_simulation_window_s':[start,end],'matched_header_window_s':[first[0],last[0]],'matched_odometry_messages':len(matches),'bag_first_record_ns':first_record,'first_matched_record_ns':first[1],'last_matched_record_ns':last[1],'start_offset_s':(first[1]-first_record)/1e9,'playback_duration_s':(last[1]-first[1])/1e9+.10,'clock_mode':'Replay the recorded /clock topic; do not generate an epoch clock from wall-time storage timestamps.','alignment':'Select recorded ground-truth headers within the CSV interval. Offset/duration use original bag recording timestamps, not header-time subtraction.'};out=Path(a.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
