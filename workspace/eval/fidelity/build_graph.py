#!/usr/bin/env python3
"""Build a fixed SLAM Toolbox graph from a separate measured mapping run.

Only measured scans and local odometry TF are replayed. A declared operator
SE(2) survey registration is the single map anchor, not a simulator pose stream.
The original bag and graph are never modified or overwritten.
"""
import argparse,csv,hashlib,json,math,os,signal,subprocess,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]

def sha(path):
 h=hashlib.sha256()
 with path.open('rb') as f:
  for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
 return h.hexdigest()

def graph_metadata(provenance,result):
 if provenance.get('truth_replayed') is not False or provenance.get('amcl_replayed') is not False:
  raise ValueError('A measured graph must exclude truth and global-localizer replay')
 resources=result['resources_sha256']
 if set(resources)!={'graph.posegraph','graph.data'}:raise ValueError('Incomplete serialized graph pair')
 site={'university':'g1_mainfloor_realistic','g1_mainfloor_realistic':'g1_mainfloor_realistic','hall_mu':'hall_mu'}[provenance['scenario']]
 return dict(provenance,site=site,resources_sha256={ext:resources['graph'+ext] for ext in ('.posegraph','.data')},
             mapping_result=result,model_revision='fixed measured SLAM Toolbox pose graph; built offline from independent measured traversal')

def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('run',type=Path)
 p.add_argument('--output',type=Path,required=True)
 p.add_argument('--rate',type=float,default=1.)
 p.add_argument('--source-label',default='',help='portable provenance label for the mapping run')
 p.add_argument('--coverage',default='only the supplied mapping traversal; not a claim of full-building coverage')
 args=p.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
 import rclpy,rosbag2_py,yaml
 from rclpy.node import Node
 from rclpy.serialization import deserialize_message,serialize_message
 from rclpy.qos import QoSProfile,DurabilityPolicy
 from tf2_msgs.msg import TFMessage
 from geometry_msgs.msg import TransformStamped,PoseWithCovarianceStamped
 from nav_msgs.srv import GetMap
 from slam_toolbox.srv import SerializePoseGraph
 from rcpt_mujoco.case_runner import _stop_launch
 run=json.loads((args.run/'run.json').read_text());start=run['start'];source=args.run/'measurements'
 if run['mode']!='sensor_based':raise ValueError('Mapping replay requires measured sensor-based odometry, not ground-truth TF')
 reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(source),storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
 writer=rosbag2_py.SequentialWriter();filtered=out/'mapping';writer.open(rosbag2_py.StorageOptions(uri=str(filtered),storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
 kinds={'/tf':'tf2_msgs/msg/TFMessage','/tf_static':'tf2_msgs/msg/TFMessage','/localization/scan':'sensor_msgs/msg/LaserScan'}
 for name,kind in kinds.items():writer.create_topic(rosbag2_py.TopicMetadata(name=name,type=kind,serialization_format='cdr'))
 kept={name:0 for name in kinds};edges=set();first=None;last=None
 allowed={('odom','base_footprint'),('base_footprint','base_link')}
 while reader.has_next():
  topic,data,t=reader.read_next()
  if topic not in kinds:continue
  if topic in ('/tf','/tf_static'):
   msg=deserialize_message(data,TFMessage);msg.transforms=[tr for tr in msg.transforms if (tr.header.frame_id,tr.child_frame_id) in allowed]
   if not msg.transforms:continue
   edges.update((tr.header.frame_id,tr.child_frame_id) for tr in msg.transforms);data=serialize_message(msg)
  elif topic=='/localization/scan':first=t if first is None else first;last=t
  writer.write(topic,data,t);kept[topic]+=1
 writer=None
 if kept['/localization/scan']<10:raise RuntimeError('Insufficient measured mapping scans')
 params=yaml.safe_load((ROOT/'src/rcpt_bringup/config/slam_g1.yaml').read_text())['slam_toolbox']['ros__parameters']
 params.update(use_sim_time=True,mode='mapping',scan_topic='/localization/scan',odom_frame='survey_odom',
               map_frame='map',base_frame='base_footprint',enable_interactive_mode=False,map_update_interval=1.,transform_timeout=.5)
 cfg=out/'mapper.yaml';cfg.write_text(yaml.safe_dump({'slam_toolbox':{'ros__parameters':params}}))
 metadata=dict(source_run=args.source_label or args.run.name,source_bags={p.name:sha(p) for p in source.glob('*.db3')},
  robot=run['robot'],scenario=run['scenario'],operator_anchor=start,anchor_source=run['initial_prior_source'],
  replay_topics=kept,replay_tf_edges=sorted(edges),truth_replayed=False,amcl_replayed=False,
  graph_prior='fixed measured mapping trajectory with declared map registration; not rebuilt per navigation test',
  coverage=args.coverage,
  source_commit=os.environ.get('RCPT_SOURCE_COMMIT','unavailable in isolated source mount'),
  build_script_sha256=sha(Path(__file__)),
  slam_version=subprocess.check_output(['dpkg-query','-W','-f=${Version}','ros-humble-slam-toolbox'],text=True).strip())
 (out/'provenance.json').write_text(json.dumps(metadata,indent=2)+'\n')
 rclpy.init();node=Node('mapping_resource_builder');node.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
 from tf2_ros import StaticTransformBroadcaster
 anchor=TransformStamped();anchor.header.frame_id='survey_odom';anchor.child_frame_id='odom'
 anchor.transform.translation.x,anchor.transform.translation.y=map(float,start[:2]);anchor.transform.rotation.z=math.sin(start[2]/2);anchor.transform.rotation.w=math.cos(start[2]/2)
 broadcaster=StaticTransformBroadcaster(node);broadcaster.sendTransform(anchor)
 poses=[]
 node.create_subscription(PoseWithCovarianceStamped,'/pose',lambda msg:poses.append([msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,msg.pose.pose.position.x,msg.pose.pose.position.y]),100)
 log=(out/'mapping.log').open('x');proc=None;play=None
 def wait(predicate,seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   rclpy.spin_once(node,timeout_sec=.02)
   if predicate():return True
  return False
 try:
  proc=subprocess.Popen(['ros2','run','slam_toolbox','sync_slam_toolbox_node','--ros-args','--params-file',str(cfg)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  client=node.create_client(SerializePoseGraph,'/slam_toolbox/serialize_map')
  if not wait(client.service_is_ready,30):raise RuntimeError('SLAM Toolbox serialization service unavailable')
  wait(lambda:False,1.)
  bag_span_s = max(60., ((last - first) / 1e9) if (first is not None and last is not None and last > first) else 180.)
  play=subprocess.Popen(['ros2','bag','play',str(filtered),'--clock','100','--rate',str(args.rate),'--delay','1'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  if not wait(lambda:play.poll() is not None,bag_span_s/max(.1,args.rate)+60):raise TimeoutError('Mapping replay did not finish')
  if play.returncode:raise RuntimeError('Mapping replay failed')
  wait(lambda:False,4.)
  if not poses:raise RuntimeError('SLAM Toolbox produced no measured poses')
  first_error=math.dist(poses[0][1:],start[:2])
  if first_error>.3:raise RuntimeError(f'Mapping anchor mismatch: {first_error:.3f}m')
  req=SerializePoseGraph.Request();req.filename=str(out/'graph');future=client.call_async(req)
  if not wait(future.done,30):raise TimeoutError('Serialize map timeout')
  (out/'serialize.json').write_text(json.dumps({'response':str(future.result())},indent=2))
  service=node.create_client(GetMap,'/slam_toolbox/dynamic_map')
  if not wait(service.service_is_ready,10):raise RuntimeError('Generated map service unavailable')
  future=service.call_async(GetMap.Request())
  if not wait(future.done,20):raise TimeoutError('Generated map retrieval timeout')
  grid=future.result().map
  import numpy as np
  cells=np.asarray(grid.data).reshape(grid.info.height,grid.info.width)
  image=np.where(cells<0,205,np.where(cells>=65,0,254)).astype('uint8')[::-1]
  (out/'map.pgm').write_bytes(f'P5\n{grid.info.width} {grid.info.height}\n255\n'.encode()+image.tobytes())
  (out/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=grid.info.resolution,origin=[grid.info.origin.position.x,grid.info.origin.position.y,0.],negate=0,occupied_thresh=.65,free_thresh=.196)))
  with (out/'mapping_poses.csv').open('x') as stream:
   csv.writer(stream).writerows([['stamp_s','x_m','y_m'],*poses])
  resources={p.name:sha(p) for p in out.glob('graph.*') if p.is_file()}
  if set(resources)!={'graph.posegraph','graph.data'}:raise RuntimeError('Serialized graph pair missing')
  result=dict(success=True,processed_poses=len(poses),first_pose_anchor_error_m=first_error,resources_sha256=resources,known_cells=int((cells>=0).sum()),map_dimensions=[grid.info.width,grid.info.height])
  (out/'graph.graph.json').write_text(json.dumps(graph_metadata(metadata,result),indent=2)+'\n')
  (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
 finally:
  for child in (play,proc):
   if child and child.poll() is None:_stop_launch(child)
  node.destroy_node();rclpy.try_shutdown();log.close()
if __name__=='__main__':main()
