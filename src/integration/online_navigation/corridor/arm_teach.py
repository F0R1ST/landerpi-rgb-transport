"""Supported kinesthetic recording; no robot imports or output on module import."""
import json,math,statistics,time,uuid
from pathlib import Path
from .arm_motion import SDK_LIMITS
from .arm_protocol import number
from .arm_cycle import health_action

def unload_targets(human_support_confirmed):
    if human_support_confirmed is not True:raise ValueError('human_support_required_before_unloading')
    return [(i,0) for i in (1,2,3,4)]

def teaching_snapshot(samples,limits):
    if len(samples)<5:raise ValueError('need_five_physical_samples')
    rows=samples[-5:]
    if rows[-1]['stamp']-rows[0]['stamp']<.5:raise ValueError('need_stable_sampling_interval')
    for row in rows:
        if row.get('source')!='physical_bus_servo_feedback':raise ValueError('physical_feedback_required')
        p=row.get('physical',{});torque=row.get('torque',{})
        if any(i not in p or not number(p[i]) or not 0<=p[i]<=1000 for i in (1,2,3,4,5,10)):raise ValueError('physical_feedback_incomplete')
        if any(torque.get(i)!=(0 if i in (1,2,3,4) else 1) for i in (1,2,3,4,5,10)):raise ValueError('manual_torque_state_changed')
    if any(max(r['physical'][i] for r in rows)-min(r['physical'][i] for r in rows)>4 for i in range(1,6)):raise ValueError('pose_not_stable')
    q=[statistics.median(r['physical'][i] for r in rows) for i in range(1,6)]
    if any(not low<=v<=high for v,(low,high) in zip(q,SDK_LIMITS)):raise ValueError('recorded_pose_outside_sdk_limits')
    return {'joint_pulses':q,'gripper_pulse':statistics.median(r['physical'][10] for r in rows),
            'within_execution_policy':all(low<=v<=high for v,(low,high) in zip(q,limits)),
            'source':'physical_bus_servo_feedback','sample_count':5,'recorded_at':rows[-1]['stamp']}

def reload_schedule(pose,fresh):
    if max(abs(fresh['physical'][i]-pose['joint_pulses'][i-1]) for i in range(1,5))>4:raise ValueError('supported_arm_moved_after_capture')
    current=[fresh['physical'][i] for i in range(1,6)]
    if any(not low<=v<=high for v,(low,high) in zip(current,SDK_LIMITS)):raise ValueError('reload_outside_sdk')
    return [{'position':[(i,round(current[i-1])) for i in (1,2,3,4)],'torque':[]},
            {'position':[],'torque':[(i,1) for i in (1,2,3,4)]}]

def run_basket_teaching(hardware,node,folder,check,emit,initial_state,limits):
    """WAIT_SUPPORT -> MANUAL -> record current target -> hold -> open at target.

    A control file is the operator handshake. No timeout reload or automatic
    return motion is permitted while the operator may be supporting the arm.
    """
    from ros_robot_controller_msgs.msg import SetBusServoState,BusServoState
    from servo_controller_msgs.msg import ServoStateList
    folder=Path(folder);folder.mkdir(exist_ok=True)
    nonce=uuid.uuid4().hex;phase='WAIT_SUPPORT';processed=set();trace=[];capture=False;cache={}
    publisher=node.create_publisher(SetBusServoState,'/ros_robot_controller/bus_servo/set_state',10)
    def cached(message):cache.update(stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9,positions={s.id:int(s.position) for s in message.servo_state})
    subscription=node.create_subscription(ServoStateList,'/controller_manager/servo_states',cached,10)
    trace_file=(folder/'manual_path.jsonl').open('w')
    (folder/'start_state.json').write_text(json.dumps({'physical':initial_state,'source':'physical_bus_servo_feedback'},indent=2))
    def status(**kw):
        data={'session_nonce':nonce,'phase':phase,'stamp':time.time(),**kw}
        temporary=folder/'status.tmp';temporary.write_text(json.dumps(data,indent=2));temporary.replace(folder/'status.json')
    def raw_read_once():
        request=hardware.State.Request()
        for i in (1,2,3,4,5,10):
            c=hardware.Cmd();c.id=i;c.get_position=1;c.get_torque_state=1;c.get_temperature=1;c.get_voltage=1;request.cmd.append(c)
        future=hardware.reader.call_async(request);deadline=time.monotonic()+3
        while not future.done():
            check()
            if time.monotonic()>deadline:future.cancel();raise RuntimeError('teaching_feedback_timeout_keep_supporting')
            time.sleep(.01)
        response=future.result()
        if response is None or len(response.state)!=6 or any(not(s.position and s.enable_torque and s.temperature and s.voltage) for s in response.state):raise RuntimeError('teaching_feedback_incomplete_keep_supporting')
        rows=response.state;temps=[int(s.temperature[0]) for s in rows];volts=[int(s.voltage[0]) for s in rows]
        health_action(temps,volts)
        return {'stamp':time.time(),'source':'physical_bus_servo_feedback',
                'physical':{i:float(s.position[0]) for i,s in zip((1,2,3,4,5,10),rows)},
                'torque':{i:int(s.enable_torque[0]) for i,s in zip((1,2,3,4,5,10),rows)},
                'temperatures':temps,'voltages':volts}
    def raw_read():
        for attempt in range(3):
            try:return raw_read_once()
            except RuntimeError as exc:
                if str(exc)!='teaching_feedback_incomplete_keep_supporting' or attempt==2:raise
                check();time.sleep(.05)
    def set_state(positions,values):
        if publisher.get_subscription_count()!=1:raise RuntimeError('torque_driver_not_unique')
        if any(p.node_name!=node.get_name() for p in node.get_publishers_info_by_topic('/ros_robot_controller/bus_servo/set_state')):raise RuntimeError('competing_torque_publisher')
        msg=SetBusServoState();msg.duration=.3
        entries={i:BusServoState() for i in set(i for i,_ in [*positions,*values])}
        for i,position in positions:
            if i not in (1,2,3,4):raise ValueError('cannot_retarget_gripper_or_wrist')
            entries[i].present_id=[1,i];entries[i].position=[1,position]
        for i,on in values:
            if i not in (1,2,3,4):raise ValueError('cannot_change_gripper_or_wrist_torque')
            entries[i].present_id=[1,i];entries[i].enable_torque=[1,on]
        msg.state=list(entries.values())
        publisher.publish(msg)
    def torque(values):set_state([],values)
    try:
        last=raw_read();status(physical=last['physical'],torque=last['torque'])
        emit('teach_ready_support_required',folder=str(folder),session_nonce=nonce,physical=last['physical'])
        while True:
            check();last=raw_read()
            if phase=='MANUAL':
                trace.append(last);trace_file.write(json.dumps(last)+'\n');trace_file.flush()
            control=folder/'control.json';command=None
            if control.exists():
                try:
                    value=json.loads(control.read_text())
                    if (value.get('session_nonce')==nonce and value.get('id') not in processed and
                            0<=time.time()-value.get('stamp',0)<=5):
                        command=value;processed.add(value['id'])
                except (OSError,ValueError,TypeError):pass
            if command is not None:
                if phase=='WAIT_SUPPORT' and command.get('command')=='return' and command.get('hands_clear') is True:
                    emit('teaching_canceled_returning');return {'resume_original_return':True}
                if phase=='WAIT_SUPPORT' and command.get('command')=='unload':
                    targets=unload_targets(command.get('human_support_confirmed'))
                    if not 210<=last['physical'][10]<=475:raise RuntimeError('no_held_cube_for_teaching')
                    if any(last['torque'].get(i)!=1 for i in (1,2,3,4,5,10)):raise RuntimeError('initial_torque_state_invalid')
                    torque(targets);time.sleep(.15);last=raw_read()
                    if any(last['torque'].get(i)!=(0 if i in (1,2,3,4) else 1) for i in (1,2,3,4,5,10)):raise RuntimeError('unload_not_confirmed_continue_supporting')
                    phase='MANUAL';trace.append(last);trace_file.write(json.dumps(last)+'\n');trace_file.flush()
                    status(physical=last['physical'],torque=last['torque']);emit('teaching_manual_ready',unloaded_ids=[1,2,3,4],kept_enabled=[5,10])
                elif phase=='MANUAL' and command.get('command')=='capture_and_release' and command.get('human_support_confirmed') is True and command.get('gripper_clear') is True:
                    capture=True;emit('teaching_capture_waiting_for_stable_pose')
            if phase=='MANUAL' and capture:
                try:pose=teaching_snapshot(trace,limits)
                except ValueError as exc:
                    status(recording_wait=str(exc),physical=last['physical'],torque=last['torque']);time.sleep(.15);continue
                if not 210<=pose['gripper_pulse']<=475:raise RuntimeError('cube_contact_lost_before_recording')
                xyz,quat=hardware.fk.get_fk(hardware.pulse2angle(pose['joint_pulses']))
                pose.update(sdk_position_m=[float(v) for v in xyz],sdk_quaternion_xyzw=[quat.x,quat.y,quat.z,quat.w],
                            coordinate_frame='installed_SDK_arm_base_attached_to_car',manual_route_samples=len(trace),
                            automatic_replay_verified=False,calibration_promoted=False)
                (folder/'basket_release_pose.json').write_text(json.dumps(pose,indent=2))
                # Position-only then enable-only on one RELIABLE DDS writer:
                # driver callbacks and serial frames preserve this order.
                # No cross-topic race with the manager's old carry target.
                fresh_sample=raw_read();schedule=reload_schedule(pose,fresh_sample)
                for step in schedule:set_state(step['position'],step['torque'])
                time.sleep(.35);check();last=raw_read()
                if any(last['torque'].get(i)!=1 for i in (1,2,3,4,5,10)):raise RuntimeError('reload_not_confirmed_keep_supporting')
                if max(abs(last['physical'][i]-pose['joint_pulses'][i-1]) for i in range(1,5))>12:raise RuntimeError('reload_pose_changed_keep_supporting')
                target=schedule[0]['position'];sent_at=node.get_clock().now().nanoseconds*1e-9
                if hardware.publisher.get_subscription_count()!=1:raise RuntimeError('position_controller_not_unique_keep_supporting')
                hardware.send_position(hardware.publisher,.3,target);until=time.monotonic()+3
                while not (cache.get('stamp',0)>=sent_at and all(cache.get('positions',{}).get(i)==v for i,v in target)):
                    check()
                    if time.monotonic()>until:raise RuntimeError('new_target_cache_not_confirmed_keep_supporting')
                    time.sleep(.02)
                hardware.send_position(hardware.publisher,.5,[(10,200)]);time.sleep(.7);last=raw_read()
                if not 100<=last['physical'][10]<=228:raise RuntimeError('basket_release_not_confirmed_keep_supporting')
                phase='RECORDED_RELEASED_HOLDING';status(pose_file=str(folder/'basket_release_pose.json'),physical=last['physical'],torque=last['torque'])
                result={'pose':pose,'physical':last['physical'],'released':True,'hand_clear_required_before_replay':True}
                (folder/'teaching_result.json').write_text(json.dumps(result,indent=2));emit('basket_pose_recorded_and_released',**result)
                return result
            status(physical=last['physical'],torque=last['torque']);time.sleep(.15)
    except Exception as exc:
        status(error=str(exc),keep_supporting=True);emit('teaching_stopped_keep_supporting',phase=phase,error=str(exc));raise
    finally:trace_file.close();node.destroy_subscription(subscription);node.destroy_publisher(publisher)
