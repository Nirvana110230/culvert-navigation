#!/usr/bin/env python3
"""ROS Humble transport/clock/service test with an explicit deterministic worker."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.utilities import get_rmw_implementation_identifier
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


def run(d, output):
    if os.environ.get('ROS_DOMAIN_ID')!='97' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise ValueError('test requires isolated localhost domain 97')
    profile=d/'loopback.xml'
    profile.write_text('''<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
<transport_descriptors><transport_descriptor><transport_id>loopback_udp</transport_id><type>UDPv4</type>
<interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList></transport_descriptor></transport_descriptors>
<participant profile_name="local_test" is_default_profile="true"><rtps>
<builtin><metatrafficUnicastLocatorList><locator><udpv4><address>127.0.0.1</address></udpv4></locator></metatrafficUnicastLocatorList>
<initialPeersList><locator><udpv4><address>127.0.0.1</address></udpv4></locator></initialPeersList></builtin>
<userTransports><transport_id>loopback_udp</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports>
</rtps></participant></profiles>''')
    os.environ.update(ROS_LOG_DIR=str(d/'roslog'),CULVERT_FAULT_DIR=str(d),OPENBLAS_NUM_THREADS='1',
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(profile))
    rclpy.init()
    probe=rclpy.create_node('r3_transport_probe')
    prefix='/culvert_test/localization/'
    events,states,poses,corr,tfs,permits=[],[],[],[],[],[]
    for typ,suffix,callback in [(String,'decision',lambda m:events.append(json.loads(m.data))),
                                (String,'state',lambda m:states.append(json.loads(m.data))),
                                (PoseStamped,'map_pose',poses.append),(TransformStamped,'correction',corr.append),
                                (TFMessage,'tf',tfs.append),(Bool,'navigation_permit',lambda m:permits.append(m.data))]:
        probe.create_subscription(typ,prefix+suffix,callback,64)
    clock=probe.create_publisher(Clock,'/clock',32)
    odom=probe.create_publisher(Odometry,'/culvert_test/odom',8)
    cloud=probe.create_publisher(PointCloud2,'/culvert_test/localization_cloud',8)
    params=probe.create_client(SetParameters,'/culvert_localization_r3/set_parameters')
    recover=probe.create_client(Trigger,prefix+'recover')
    reload_map=probe.create_client(Trigger,prefix+'reload_map')
    checks,proc=[],None
    evidence=dict(protocol='real ROS Humble DDS, simulated measurement clock, controlled R2 Python worker',
                  domain=97,mode='B',checks=checks,platform=platform.platform(),python=sys.version,
                  rmw=get_rmw_implementation_identifier(),discovery_transport='test-local explicit UDP 127.0.0.1',
                  source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
                      [Path(__file__),Path(__file__).with_name('fault_server.py'),
                       *(Path(__file__).resolve().parents[1]/'scripts'/n for n in
                         ('localizer.py','localization_io.py','localization_state.py','localizer_r3.py','r3_workers.py'))]})
    worker=d/'fault_server'
    shutil.copyfile(Path(__file__).with_name('fault_server.py'),worker)
    worker.chmod(0o755)
    map_file=d/'fixture.bin'
    map_file.write_bytes(b'R3 ROS transport fixture')
    manifest=dict(id='transport_map',version='v1',sha256=hashlib.sha256(map_file.read_bytes()).hexdigest(),
                  frame='r3_transport_map',units='m',gravity='test',origin='test',path=map_file.name)
    manifest_file=d/'map.json'
    manifest_file.write_text(json.dumps(manifest))
    def cue(cue_id):
        entries=[dict(id='entrance',place_id='room',matrix=np.eye(4).tolist())]
        if cue_id=='new-version':
            entries.append(dict(id='second_start',place_id='room',matrix=np.eye(4).tolist()))
        return json.dumps(dict(map_id=manifest['id'],version=manifest['version'],sha256=manifest['sha256'],
                               cue_id=cue_id,entries=entries))
    def worker_fault(weak=False,delay=0.):
        update=dict(weak_ratio_se3=.1,quality=dict(H_xy_scaled_yaw=np.diag([.2,.3,.4]).tolist(),scale_m=2.))
        if weak:
            update.update(accepted=False,reason='weak_geometry',failed_gates=['weak_geometry'])
            update['quality']['H_xy_scaled_yaw']=np.diag([.00001,.3,.4]).tolist()
        tmp=d/'fault_next.json'
        tmp.write_text(json.dumps(dict(delay_s=delay,override=update)))
        tmp.replace(d/'fault.json')
    worker_fault()
    config=dict(use_sim_time=True,mode='B',backend='gicp',server_path=str(worker),map_manifest=str(manifest_file),
                entry_priors_json=cue('start'),match_hz=12.,threads=1,budget_ms=350.,group_budget_ms=550.,
                pair_timeout_s=.12,stream_timeout_s=.65,max_stamp_age_s=.75,group_max_stamp_age_s=1.10,
                max_future_s=.05,publish_test_tf=True,
                record_path=str(d/'events.jsonl'))
    yaml_path=d/'params.yaml'
    yaml_path.write_text(yaml.safe_dump({'culvert_localization_r3':{'ros__parameters':config}}))
    def spin(seconds=.05):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(probe,timeout_sec=min(max(end-time.monotonic(),0.),.02))
    def wait(predicate,seconds=3.):
        end=time.monotonic()+seconds
        while time.monotonic()<end and not predicate():
            spin(.015)
        return bool(predicate())
    def check(name,ok):
        checks.append(dict(name=name,passed=bool(ok)))
        if not ok:
            raise AssertionError(name)
    stamp=50_000_000_000
    index=0
    def ts(n):
        sec,ns=divmod(n,10**9)
        return Time(sec=sec,nanosec=ns)
    def advance():
        nonlocal stamp,index
        stamp+=110_000_000
        index+=1
        clock.publish(Clock(clock=ts(stamp)))
        spin(.025)
    def send(offset=0,repeat=False):
        if not repeat:
            advance()
        o=Odometry()
        o.header.frame_id,o.child_frame_id='test_odom','test_base_link'
        o.header.stamp=ts(stamp)
        o.pose.pose.orientation.w=1.
        p=PointCloud2()
        p.header.frame_id,p.header.stamp='test_base_link',ts(stamp+offset)
        p.height,p.width,p.point_step,p.row_step=1,40,12,480
        p.fields=[PointField(name=k,offset=4*i,datatype=7,count=1) for i,k in enumerate('xyz')]
        p.data=(np.arange(120,dtype='<f4')+index*.01).tobytes()
        odom.publish(o)
        cloud.publish(p)
    def frame():
        start=len(events)
        send()
        if not wait(lambda:any(r['kind']=='match' and r['stamp_ns']==stamp for r in events[start:])):
            raise AssertionError(('missing_match',events[-3:]))
        r=next(r for r in events[start:] if r['kind']=='match' and r['stamp_ns']==stamp)
        spin(.085)
        return r
    def aged_result(age_ns):
        nonlocal stamp
        start=len(events)
        send()
        observed=stamp
        if not wait(lambda:any(r['kind']=='submit' and r['stamp_ns']==observed for r in events[start:])):
            raise AssertionError('aged group was not dispatched')
        stamp+=age_ns
        clock.publish(Clock(clock=ts(stamp)))
        if not wait(lambda:any(r['kind']=='match' and r['stamp_ns']==observed for r in events[start:])):
            raise AssertionError('aged group did not return')
        spin(.085)
        return next(r for r in events[start:] if r['kind']=='match' and r['stamp_ns']==observed)
    def call(client,req):
        f=client.call_async(req)
        if not wait(f.done):
            raise TimeoutError('service did not respond')
        return f.result()
    def change_cue(name):
        p=Parameter(name='entry_priors_json',value=ParameterValue(type=ParameterType.PARAMETER_STRING,string_value=cue(name)))
        return call(params,SetParameters.Request(parameters=[p])).results[0].successful
    try:
        spin(.25)
        check('isolated_domain_before_start',set(probe.get_node_names())=={probe.get_name()})
        log=d/'node.log'
        with log.open('w') as f:
            proc=subprocess.Popen([sys.executable,'-B',str(Path(__file__).resolve().parents[1]/'scripts/localizer_r3.py'),
                                   '--ros-args','--params-file',str(yaml_path)],stdout=f,stderr=subprocess.STDOUT)
        check('actual_node_and_verified_fixture_loaded',
              wait(lambda:any(s.get('map') and s['map']['version']=='v1' and not s['map_issue'] for s in states) and
                   odom.get_subscription_count()>0 and cloud.get_subscription_count()>0,10.))
        send(offset=1)
        check('one_nanosecond_mismatch_is_dropped',wait(lambda:any(e['reason']=='pair_timeout' for e in events)) and
              not poses and not corr)
        first=frame()
        send(repeat=True)
        check('duplicate_does_not_vote',wait(lambda:any(e['reason']=='duplicate' for e in events)) and
              len([e for e in events if e['kind']=='match'])==1 and first['confirmations']==1)
        second,third=frame(),frame()
        check('three_distinct_measurements_before_transform',not second['accepted'] and third['accepted'] and
              wait(lambda:len(corr)==len(poses)==len(tfs)==1))
        check('tf_is_isolated_and_measurement_stamped',tfs[-1].transforms[0].header.frame_id=='test_map' and
              tfs[-1].transforms[0].child_frame_id=='test_odom' and corr[-1].header.stamp==ts(stamp) and
              corr[-1].header.frame_id==manifest['frame'] and corr[-1].child_frame_id=='test_odom' and
              not probe.get_publishers_info_by_topic('/tf'))
        worker_fault(weak=True)
        bad=[frame() for _ in range(3)]
        check('weak_geometry_loses_and_closes_global_outputs',bad[-1]['state']=='LOST' and
              bad[0]['candidates'][0]['weak_axes']==['longitudinal'] and len(tfs)==1)
        worker_fault()
        restored=[frame() for _ in range(4)]
        check('short_loss_recovers_automatically_on_four_new_stamps',
              [r['state'] for r in restored]==['RECOVERING']*3+['TRACKING'] and len(tfs)==2)
        count=len(tfs)
        for _ in range(25):
            advance()
            spin(.085)
        check('long_stream_stop_revokes_pose_and_tf',states[-1]['state']=='LOST' and
              states[-1]['T_map_W'] is None and len(tfs)==count)
        check('old_cue_refused',not call(recover,Trigger.Request()).success)
        check('new_cue_reopens_bounded_entry_search',change_cue('new-cue') and call(recover,Trigger.Request()).success)
        fresh=[frame() for _ in range(4)]
        check('external_recovery_needs_four_new_stamps',[r['state'] for r in fresh]==['RECOVERING']*3+['TRACKING'])
        worker_fault(delay=.20)
        start=len(events)
        send()
        check('old_map_match_submitted',wait(lambda:any(r['kind']=='submit' for r in events[start:])))
        manifest['version']='v2'
        manifest_file.write_text(json.dumps(manifest))
        check('runtime_parameters_and_map_reload',change_cue('new-version') and call(reload_map,Trigger.Request()).success)
        check('late_previous_epoch_discarded',wait(lambda:any(r['reason']=='late_result' for r in events[start:])) and
              wait(lambda:any(r['kind']=='map' and r['reason']=='loaded' and r['map_version']=='v2' for r in events[start:])))
        check('new_map_has_no_inherited_correction',states[-1]['last_valid_stamp_ns'] is None and not states[-1]['localization_valid'])
        worker_fault(delay=.08)
        group=aged_result(952_000_000)
        check('freshness_of_whole_search_group_uses_its_dispatch_phase',group['confirmations']==1 and
              group['submitted_state']=='INITIALIZING' and len(group['replies'])==2 and group['result_max_age_s']==1.10 and
              abs(group['result_age_s']-.952)<1e-8 and not group['accepted'])
        ordinary=[frame() for _ in range(4)]
        check('new_map_does_acquire_on_independent_fresh_groups',ordinary[-1]['state']=='TRACKING')
        count=len(tfs)
        single=aged_result(900_000_000)
        check('old_single_tracking_result_is_refused_after_real_ROS_transport',
              single['submitted_state']=='TRACKING' and len(single['replies'])==1 and single['result_max_age_s']==.75 and
              abs(single['result_age_s']-.90)<1e-8 and single['reason']=='stale_stamp' and not single['accepted'] and len(tfs)==count)
        check('navigation_permit_always_false',permits and not any(permits) and all(not r['navigation_permit'] for r in states))
        evidence.update(match_count=len([r for r in events if r['kind']=='match']),map_pose_count=len(poses),
                        correction_count=len(corr),isolated_tf_count=len(tfs),
                        observed_states=sorted({r['state'] for r in states}))
    finally:
        evidence['discovery']=dict(nodes=probe.get_node_names(),odometry_readers=odom.get_subscription_count(),
                                   scan_readers=cloud.get_subscription_count(),states_received=len(states))
        if (d/'events.jsonl').exists():
            evidence['local_events_end']=[(r['kind'],r['reason']) for r in
                (json.loads(line) for line in (d/'events.jsonl').read_text().splitlines()[-5:])]
        if proc:
            proc.send_signal(signal.SIGTERM)
            try: code=proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                proc.kill()
                code=proc.wait()
            evidence['node_exit']=code
            evidence['log_tail']=(d/'node.log').read_text()[-2048:]
        probe.destroy_node()
        rclpy.try_shutdown()
        with output.open('x',encoding='utf-8') as f:
            json.dump(evidence,f,indent=2)
            f.write('\n')
    if proc and code!=0: raise RuntimeError('node exit '+str(code))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    a=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='culvert-state-r3-') as tmp:
        run(Path(tmp),a.output)
