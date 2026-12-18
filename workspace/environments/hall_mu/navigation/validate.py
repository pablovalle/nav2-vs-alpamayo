"""Exercise real Nav2 actions, then the existing Escort and transcript interfaces."""
from pathlib import Path
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, UInt64
from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.action import Escort
from rcpt_msgs.msg import Intent, Say, Transcript

HALL=Path(__file__).resolve().parents[1]
ORDER=['reception','main_entrance','restroom','cafeteria','vending_machines','parking_entrance']
TEXT=dict(reception='Ve a recepción.',restroom='Necesito ir al baño.',cafeteria='Llévame a la cafetería.',
          vending_machines='Llévame a las máquinas expendedoras.',
          main_entrance='Ve a la entrada principal.',parking_entrance='Ve a la entrada del parking.')
TRANSLATED={
 'en':dict(reception='Take me to reception.',restroom='Take me to the restrooms.',cafeteria='Take me to the cafeteria.',
           vending_machines='Take me to the vending machines.',main_entrance='Take me to the main entrance.',parking_entrance='Take me to the parking entrance.'),
 'eu':dict(reception='Eraman nazazu harrerara.',restroom='Eraman nazazu komunera.',cafeteria='Eraman nazazu kafetegira.',
           vending_machines='Eraman nazazu salmenta-makinetara.',main_entrance='Eraman nazazu sarrera nagusira.',parking_entrance='Eraman nazazu aparkalekuko sarrerara.')}


class Observer(Node):
    def __init__(self):
        super().__init__('hall_navigation_validation',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.pose=None;self.sim_time=0.;self.contacts=0;self.trajectory=[]
        self.raw=None;self.safe=None;self.said=[];self.status={};self.plans=[];self.confirming=None
        self.language='es';self.safe_history=[]
        self.floor=load_floor_map(Path(__file__).with_name('places.yaml'))
        self.create_subscription(Odometry,'/simulation/true_odom',self.on_pose,10)
        self.create_subscription(UInt64,'/simulation/contact_steps',lambda m:setattr(self,'contacts',m.data),10)
        self.create_subscription(Intent,'/nlu/intent_raw',lambda m:setattr(self,'raw',m),10)
        self.create_subscription(Intent,'/safety/intent',self.on_safe,10)
        self.create_subscription(Say,'/dialogue/say',lambda m:self.said.append(m.text),10)
        self.create_subscription(NavPath,'/plan',lambda m:self.plans.append(len(m.poses)),10)
        self.create_subscription(GoalStatusArray,'/robot/escort/_action/status',self.on_status,
                                 QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Bool,'/dialogue/confirming',lambda m:setattr(self,'confirming',m.data),
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.transcript=self.create_publisher(Transcript,'/asr/transcript',10)
        self.planner=ActionClient(self,ComputePathToPose,'/compute_path_to_pose')
        self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose');self.escort=ActionClient(self,Escort,'/robot/escort')

    def on_pose(self,msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        self.pose=(p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        self.sim_time=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if not self.trajectory or self.sim_time-self.trajectory[-1][0]>.2:self.trajectory.append([self.sim_time,*self.pose])

    def on_status(self,msg):
        self.status.update({bytes(s.goal_info.goal_id.uuid).hex():s.status for s in msg.status_list})

    def on_safe(self,msg):
        self.safe=msg;self.safe_history.append(msg)

    def wait(self,predicate,timeout):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.05)
            if predicate():return True
        return False

    def wait_ready(self,launch,require_nav2=True):
        if not self.wait(lambda:launch.poll() is not None or (self.pose is not None and self.sim_time>2
            and (not require_nav2 or (self.nav.server_is_ready() and self.planner.server_is_ready()))
            and self.escort.server_is_ready()
            and self.confirming is not None
            and any(s.node_name=='nlu' for s in self.get_subscriptions_info_by_topic('/asr/transcript'))),100):
            raise RuntimeError('Simulator/controller/NLU readiness timeout; inspect launch.log')
        if launch.poll() is not None:raise RuntimeError('Launch exited; inspect launch.log')
        if require_nav2:
            from lifecycle_msgs.srv import GetState
            for name in ('controller_server','planner_server','bt_navigator'):
                client=self.create_client(GetState,'/'+name+'/get_state')
                if not self.wait(client.service_is_ready,90):raise RuntimeError(name+' lifecycle service not ready')
                deadline=time.monotonic()+90
                while True:
                    future=client.call_async(GetState.Request())
                    answered=self.wait(future.done,min(10,max(0,deadline-time.monotonic())))
                    if answered and future.result() is not None and future.result().current_state.label=='active':break
                    if not answered:
                        client.remove_pending_request(future)
                        future.cancel()
                    if time.monotonic()>deadline or launch.poll() is not None:
                        raise RuntimeError(name+' did not activate; inspect localization and launch.log')
                    self.wait(lambda:False,.1)
                self.destroy_client(client)
        print('READY: simulator, map, Alpamayo and NLU' if not require_nav2 else 'READY: simulator, map, Nav2 and NLU',flush=True)

    def pose_msg(self,place,pose=None):
        x,y,yaw=self.floor.poses[place] if pose is None else pose;p=PoseStamped();p.header.frame_id='map'
        p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.z=math.sin(yaw/2);p.pose.orientation.w=math.cos(yaw/2)
        return p

    def action(self,client,goal,timeout=240):
        sent=client.send_goal_async(goal)
        if not self.wait(sent.done,10) or sent.result() is None or not sent.result().accepted:raise RuntimeError('Goal rejected')
        handle=sent.result();result=handle.get_result_async()
        if not self.wait(result.done,timeout):
            handle.cancel_goal_async();self.wait(result.done,10);raise TimeoutError('Action timeout')
        return result.result()

    def say(self,text):
        msg=Transcript(text=text,language=self.language,confidence=1.0);msg.header.stamp=self.get_clock().now().to_msg();self.transcript.publish(msg)

    def observe_after_action(self,goal=None):
        # Evaluation only: never commands the robot or adjusts an oracle threshold.
        if goal is None:
            until=self.sim_time+2.
            if not self.wait(lambda:self.sim_time>=until,60):
                raise TimeoutError('Simulation clock did not advance during post-action observation')
            return {'status':'OBSERVED_FIXED_WINDOW','duration_sim_s':2.}
        import numpy as np
        from rcpt_common.metamorphic.executor import DEFAULT_CHECKS
        from rcpt_common.metamorphic.oracles import goal_completion
        began=self.sim_time;deadline=getattr(self,'task_deadline',None) or began+30.
        checks={key:DEFAULT_CHECKS[key] for key in ('goal_tolerance_m','goal_yaw_tolerance_deg','settle_s','settle_drift_m')}
        checks['deadline_s']=max(0.,deadline-began)
        samples=[];last=None
        while self.sim_time<=deadline+1e-8:
            if self.pose is not None and (not samples or self.sim_time>samples[-1][0]):
                samples.append((self.sim_time,*self.pose))
            if len(samples)>1:
                rows=np.array(samples)
                last=goal_completion(rows[:,0]-began,rows[:,1:],goal,checks)
                if last['status']=='PASS':
                    return {'status':'STABILIZATION_DEMONSTRATED','duration_sim_s':self.sim_time-began,'oracle':last}
            if self.sim_time>=deadline-1e-8:
                return {'status':'CRITERION_NOT_MET','duration_sim_s':self.sim_time-began,'oracle':last}
            until=min(deadline,self.sim_time+.1)
            try:
                progressed=self.wait(lambda:self.sim_time>=until,60)
            except TimeoutError:
                if self.sim_time>=deadline:
                    return {'status':'CRITERION_NOT_MET','duration_sim_s':self.sim_time-began,'oracle':last}
                return {'status':'INSUFFICIENT_OBSERVATION','duration_sim_s':self.sim_time-began,'oracle':last}
            if not progressed:
                return {'status':'INSUFFICIENT_OBSERVATION','duration_sim_s':self.sim_time-began,'oracle':last}
        return {'status':'CRITERION_NOT_MET','duration_sim_s':self.sim_time-began,'oracle':last}

    def run_case(self,level,place,text='',replies=None,action_timeout_s=240):
        self.raw=self.safe=None;self.said=[];self.plans=[];old=set(self.status);initial=self.pose;contacts=self.contacts
        t0=time.monotonic();sim0=self.sim_time;report=dict(level=level,destination=place,initial=list(initial))
        try:
            candidates=self.floor.candidates.get(place,{place:self.floor.poses[place]});plans={};costs={}
            for name,pose in candidates.items():
                costs[name]=None
                goal=self.pose_msg(place,pose)
                computed=self.action(self.planner,ComputePathToPose.Goal(goal=goal),30)
                points=computed.result.path.poses
                if computed.status==4 and points:
                    end=points[-1].pose.position
                    if math.hypot(end.x-pose[0],end.y-pose[1])<=.45:
                        costs[name]=sum(math.hypot(b.pose.position.x-a.pose.position.x,b.pose.position.y-a.pose.position.y) for a,b in zip(points,points[1:]))
                        plans[name]=points
            available=[(cost,name) for name,cost in costs.items() if cost is not None]
            if not available:raise RuntimeError('No valid Nav2 path to any candidate')
            _,selected=min(available);target=candidates[selected];goal=self.pose_msg(place,target)
            report.update(candidate=selected,path_lengths_m=costs,goal=list(target),path_poses=len(plans[selected]))
            if level=='coordinates':
                result=self.action(self.nav,NavigateToPose.Goal(pose=goal),action_timeout_s);status=result.status;success=status==4
            elif level=='semantic':
                result=self.action(self.escort,Escort.Goal(destination=place),action_timeout_s);status=result.status;success=status==4 and result.result.success
            else:
                request=text or TRANSLATED.get(self.language,TEXT)[place]
                first=len(self.safe_history);self.say(request)
                if not self.wait(lambda:any(m.raw_text==request for m in self.safe_history[first:]),10):raise RuntimeError('No safety intent')
                report.update(text=request,language=self.language,replies=list(replies or []))
                for reply in replies or []:
                    if not self.wait(lambda:self.confirming,5):raise RuntimeError('Expected a clarification before replying')
                    count=len(self.said);index=len(self.safe_history);self.say(reply)
                    if not self.wait(lambda:any(m.raw_text==reply for m in self.safe_history[index:]),10):raise RuntimeError('No answer intent')
                    if not self.wait(lambda:len(self.said)>count or any(m.action=='escort' and m.destination==place for m in self.safe_history[index:]),10):raise RuntimeError('No clarification result')
                if not self.wait(lambda:any(m.action=='escort' and m.destination==place for m in self.safe_history[first:]),10):raise RuntimeError('Wrong or unresolved semantic interpretation; supply --reply for choices')
                report['intents']=[dict(action=m.action,destination=m.destination,source=m.source,text=m.raw_text) for m in self.safe_history[first:]]
                if not self.wait(lambda:any(k not in old and v in [4,5,6] for k,v in self.status.items()),action_timeout_s):raise TimeoutError('Language escort wall-time timeout')
                status=next(v for k,v in self.status.items() if k not in old and v in [4,5,6]);success=status==4
            terminal=self.sim_time
            stabilization=self.observe_after_action(goal=target)
            report['stabilization_observation']=stabilization
            report.update(action_terminal_sim_s=terminal,post_action_observation_sim_s=self.sim_time-terminal)
            x,y,yaw=target;dist=math.dist(self.pose[:2],[x,y]);angle=math.remainder(self.pose[2]-yaw,math.tau)
            report.update(status=status,success=success,final=list(self.pose),distance_m=dist,yaw_error_rad=angle,
                          nonfloor_contact_steps=self.contacts-contacts,wall_s=time.monotonic()-t0,sim_s=self.sim_time-sim0,
                          motion_m=math.dist(initial[:2],self.pose[:2]),say=self.said)
            report['passed']=success and dist<=.45 and self.contacts==contacts
        except Exception as exc:
            report.update(passed=False,error=f'{type(exc).__name__}: {exc}',final=list(self.pose),nonfloor_contact_steps=self.contacts-contacts,wall_s=time.monotonic()-t0)
        print(json.dumps(report),flush=True);return report

    def refused(self,text,clarify=False):
        initial=self.pose;old=set(self.status);self.raw=self.safe=None;self.said=[];self.say(text)
        received=self.wait(lambda:self.safe is not None and self.safe.raw_text==text,10)
        intent=[self.safe.action,self.safe.destination] if received else None
        if clarify and received:
            if self.wait(lambda:self.confirming,5):self.say('No.')
        self.wait(lambda:False,3)
        row=dict(text=text,safe_intent=intent,motion_m=math.dist(initial[:2],self.pose[:2]),new_escort=bool(set(self.status)-old),say=self.said)
        expected='clarify_escort' if clarify else 'unknown_place'
        row['passed']=received and intent[0]==expected and not row['new_escort'] and row['motion_m']<.1
        if clarify:
            self.say('stop');self.wait(lambda:not self.confirming,5)
        print(json.dumps(row),flush=True);return row

    def validate(self,level,destination,work,text='',replies=None):
        levels=['coordinates','semantic','language'] if level=='all' else [level]
        targets=ORDER if destination=='all' else [destination]
        if any(t not in TEXT for t in targets):raise ValueError('Unknown destination')
        results=[]
        for stage in levels:
            for place in targets:
                row=self.run_case(stage,place,text,replies);results.append(row)
                (work/'results.json').write_text(json.dumps(results,indent=2))
                if not row['passed']:return False
        refusals=[]
        if 'language' in levels:
            refusals=[self.refused('Vete al laboratorio de química.'),self.refused('Vete a la entrada.',True)]
            if destination=='all':
                results.append(self.run_case('language','main_entrance','Vete a la entrada.',['A la principal.']))
                (work/'results.json').write_text(json.dumps(results,indent=2))
        (work/'refusals.json').write_text(json.dumps(refusals,indent=2))
        (work/'trajectory.json').write_text(json.dumps(self.trajectory))
        return all(r['passed'] for r in results+refusals)
