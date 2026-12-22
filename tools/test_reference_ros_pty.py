#!/usr/bin/env python3
"""Actual ROS serial node on an isolated domain and PTY, never real USB/motors."""
import json
import math
import os
import pty
import signal
import struct
import subprocess
import time
from pathlib import Path
import rclpy
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from auto_aim_interfaces.msg import Armor, Armors, Target
from rclpy.duration import Duration

ROOT=Path(__file__).resolve().parents[1]
RUN_ROOT=Path(os.environ.get('RM_VISION_RUN_DIR', ROOT/'logs'/'reference-ros-pty'))
OUT=RUN_ROOT/'artifacts'

def crc(data):
    value=0xffff
    for byte in data:
        value^=byte
        for _ in range(8):value=(value>>1)^0x8408 if value&1 else value>>1
    return value

def case(enabled, feedback_gap=False, hold_los=False):
    master,slave=pty.openpty();port=os.ttyname(slave)
    assert port.startswith('/dev/pts/')
    os.set_blocking(master,False)
    name='held-los' if hold_los else 'recovery' if feedback_gap else 'progression' if enabled else 'baseline'
    binary=Path(os.environ.get(
        'RM_VISION_SERIAL_NODE',
        ROOT/'install/rm_serial_driver/lib/rm_serial_driver/rm_serial_driver_node'))
    command=[str(binary),'--ros-args','-r','__node:=serial_driver',
             '--params-file',str(ROOT/'src/bringup/rm_vision_bringup/config/node_params.yaml'),
             '-p','device_name:='+port,'-p','mpc.reference_progression:='+str(enabled).lower(),
             '-p','diagnostics.mpc_frame:=true','-p','aim.reference_mode:=line_of_sight',
             '-p','aim.los_hold_tracked_armor:='+str(hold_los).lower()]
    log=(OUT/('pty-'+name+'.log')).open('wb')
    child=subprocess.Popen(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();node=rclpy.create_node('isolated_reference_test')
    publisher=node.create_publisher(Target,'/tracker/target',10)
    detections=node.create_publisher(Armors,'/detector/armors',10)
    frames=[]
    node.create_subscription(String,'/serial_driver/mpc_frame',lambda m:frames.append(json.loads(m.data)),qos_profile_sensor_data)
    feedback=struct.pack('<BB6h',0x5a,0,0,0,0,0,0,0)
    feedback+=struct.pack('<H',crc(feedback))
    start=time.monotonic();next_feedback=next_target=0.;buffer=b'';wire=[]
    try:
        while time.monotonic()-start<5:
            now=time.monotonic()
            if child.poll() is not None:raise RuntimeError('serial node exited early')
            elapsed=now-start
            # Verify cold start, mid-run outage and shutdown with a silent peer.
            if now>=next_feedback and .55<elapsed<4.8 and not (feedback_gap and 2<elapsed<2.15):
                os.write(master,feedback);next_feedback=now+.01
            if now>=next_target:
                target=Target();target.header.stamp=node.get_clock().now().to_msg();target.header.frame_id='odom'
                target.tracking=True;target.id='3';target.armors_num=4
                target.position.x=3.;target.position.y=.6;target.position.z=.3
                target.radius_1=.12;target.radius_2=.26
                if hold_los:
                    phase=2*max(0.,elapsed-1.)
                    target.yaw=phase;target.v_yaw=2. if elapsed>1. else 0.
                    target.position.x=3.+.12*math.cos(phase)
                    target.position.y=.6+.12*math.sin(phase)
                    target.velocity.x=-.24*math.sin(phase)
                    target.velocity.y=.24*math.cos(phase) if elapsed>1. else 0.
                target.measurement_accepted=True
                target.pnp_quality=1.
                publisher.publish(target)
                msg=Armors()
                stamp=node.get_clock().now()
                if 3.0<elapsed<3.25:
                    stamp-=Duration(seconds=.2)
                elif 3.7<elapsed<3.95:
                    stamp+=Duration(seconds=.2)
                msg.header.stamp=stamp.to_msg()
                armor=Armor()
                armor.number=target.id
                armor.pnp_quality=1.
                msg.armors=[armor]
                detections.publish(msg)
                next_target=now+.022
            try:buffer+=os.read(master,65536)
            except BlockingIOError:pass
            while len(buffer)>=38:
                pos=buffer.find(b'\xa6')
                if pos<0:buffer=b'';break
                buffer=buffer[pos:]
                if len(buffer)<38:break
                frame=buffer[:38]
                if crc(frame[:-2])!=int.from_bytes(frame[-2:],'little'):
                    buffer=buffer[1:];continue
                wire.append(frame);buffer=buffer[38:]
            rclpy.spin_once(node,timeout_sec=.001)
            time.sleep(.001)
    finally:
        if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
        try:child.wait(timeout=5)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown();os.close(master);os.close(slave);log.close()
    assert child.returncode==0, (name, 'unclean exit',child.returncode)
    (OUT/('pty-'+name+'.jsonl')).write_text(''.join(json.dumps(f)+'\n' for f in frames))
    packets={int.from_bytes(b[2:4],'little'):b for b in wire}
    assert all(b[10:12]==b'\x28\x00' for b in wire)
    assert all(not any(b[12:36]) for b in wire if not b[1])
    matched=[f for f in frames if f['wire']['sequence'] in packets]
    assert len(matched)>100
    for f in matched:
        b=packets[f['wire']['sequence']]
        assert b==bytes.fromhex(f['wire']['hex'])
        assert f['config']['reference_progression']==enabled
        assert f['config']['feedback_origin']
        if f['initial_error'] or f['reason'].startswith(('feedback_', 'detection_')):
            assert b[1]==0,(name,f['reason'],f['wire'])
    def window(lo,hi):
        return [f for f in matched if lo<f['origin_steady_ns']*1e-9-start<hi]
    for lo,hi,reason in [(3.10,3.23,'detection_stale'),(3.8,3.93,'detection_stale'),
                         (4.86,4.97,'feedback_transport_stale')]:
        rejected=window(lo,hi)
        assert len(rejected)>=4 and all(not f['wire']['valid'] for f in rejected), (name,lo)
        assert any(f['reason']==reason for f in rejected)
    if feedback_gap:
        rejected=window(2.05,2.14)
        assert len(rejected)>=4 and all(f['reason']=='feedback_transport_stale' for f in rejected)
        assert any(f['wire']['valid'] for f in window(1.6,1.99))
        lost=False;recovered=False
        for f in window(2.05,2.8):
            if f['reason']=='feedback_transport_stale':lost=True
            if lost and f['wire']['valid']:
                assert not f['reference_carried']
                assert f['reference_initial']==f['initial_state']
                recovered=True
                break
        assert lost and recovered,'Reference must reset after feedback interruption'
    valid=[f for f in frames if f['wire']['valid']]
    raw_valid=[b for b in wire if b[1]==1]
    result={'enabled':enabled,'held_los':hold_los,'feedback_gap_test':feedback_gap,'domain':117,'fake_port':port,'frames':len(frames),'valid_frames':len(valid),
            'wire_frames':len(wire),'valid_wire_frames':len(raw_valid),
            'max_yaw_reference_rad':max((abs(f['plan'][0]) for f in valid),default=0),
            'actual_feedback_yaw_rad':0.0,'physical_hardware_used':False}
    assert len(valid)>30 and len(raw_valid)>30,result
    assert any(f['reference_carried'] for f in valid)==enabled
    assert all(f['feedback']['rpy'][2]==0 for f in valid),result
    assert all(f['config']['los_hold_tracked_armor']==hold_los for f in frames)
    if hold_los:
        # Check exact geometry before motion, then use the guarded center/yaw.
        # The final smoothing step must stay between the previous and new LOS.
        static=[f for f in window(.65,.95) if f['wire']['valid']]
        assert static and all(abs(f['reference'][0][0]-math.atan2(.6,3.))<1e-9 for f in static)
        previous=None
        for f in valid:
            assert set(f['armor_indices'])=={0}
            assert all(ref==f['reference'][0] for ref in f['reference'])
            t=f['target']
            yaw=math.atan2(t['y']-t['radius_1']*math.sin(t['yaw']),
                           t['x']-t['radius_1']*math.cos(t['yaw']))
            actual=f['reference'][0][0]
            if previous is not None and f['frame_id']==previous['frame_id']+1:
                last=previous['reference'][0][0]
                assert min(yaw,last)-1e-9<=actual<=max(yaw,last)+1e-9
            previous=f

    if enabled:assert result['max_yaw_reference_rad']>.08,result
    else:assert result['max_yaw_reference_rad']==0,result
    return result

def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='117','Run in isolated ROS_DOMAIN_ID=117'
    assert os.environ.get('ROS_LOCALHOST_ONLY')=='1','Use loopback only'
    OUT.mkdir(parents=True,exist_ok=True)
    result=[case(False),case(True),case(True,feedback_gap=True),case(True,hold_los=True)]
    (OUT/'ros-pty-los-hold-results.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
if __name__=='__main__':main()
