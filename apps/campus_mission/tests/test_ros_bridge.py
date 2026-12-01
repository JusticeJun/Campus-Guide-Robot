"""Run only with an isolated ROS_DOMAIN_ID, synthetic sensors and fake actions."""
import asyncio
import math
import json
import os
from pathlib import Path
import threading
import time
import uuid

import pytest


@pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID')!='91',reason='requires isolated domain 91')
@pytest.mark.parametrize('transport', ['raw', 'compressed'])
def test_real_ros_process_actions_map_camera_and_cancel(tmp_path, transport):
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionServer,CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from nav_msgs.msg import OccupancyGrid,Odometry,Path as RosPath
    from nav2_msgs.action import NavigateToPose,NavigateThroughPoses,ComputePathToPose
    from geometry_msgs.msg import PoseStamped,TransformStamped
    from std_msgs.msg import Bool, String
    from sensor_msgs.msg import Image as RosImage, CompressedImage
    from mavros_msgs.msg import State, StatusText, HomePosition, Mavlink
    from mavros_msgs.srv import SetMode, CommandBool, CommandHome, CommandLong
    from mavros import mavlink
    from pymavlink.dialects.v10 import ardupilotmega as dialect
    from std_srvs.srv import SetBool, Trigger
    from tf2_ros import TransformBroadcaster
    from PIL import Image
    import yaml
    from campus_mission.catalog import Catalog
    from campus_mission.bridge import RosBridge

    Image.new('L',(80,80),254).save(tmp_path/'map.pgm')
    (tmp_path/'rtabmap.yaml').write_text(yaml.safe_dump({'image':'map.pgm','resolution':.1,
        'origin':[-4.,-4.,0.],'negate':0,'occupied_thresh':.65,'free_thresh':.196}))
    config={'map_yaml':str(tmp_path/'rtabmap.yaml'),'places_file':str(tmp_path/'places.yaml'),
            'data_dir':str(tmp_path),'service_controls':True,'odom_topic':'/odom','image_topic':'/camera/test'}
    config['image_transport'] = transport
    rclpy.init()
    node=Node('mission_fake_hardware')
    controller=Node('controller_server');controller.declare_parameter('goal_checker_plugins',['goal_checker','observation_goal_checker'])
    navigator=Node('bt_navigator')
    tree=tmp_path/'default.xml';tree.write_text('<root><BehaviorTree><FollowPath path="{path}" controller_id="FollowPath" goal_checker_id="goal_checker"/></BehaviorTree></root>')
    navigator.declare_parameter('default_nav_to_pose_bt_xml',str(tree))
    navigator.declare_parameter('default_nav_through_poses_bt_xml',str(tree))
    executor=MultiThreadedExecutor(num_threads=5)
    for n in (node,controller,navigator):executor.add_node(n)
    group=ReentrantCallbackGroup()
    pos=[0.,0.,0.];observed=[];pause=[False]
    fcu = State(connected=True, armed=False, mode='CMODE(0)')
    vehicle_calls = []
    deny_arm = [False]
    arm_entered = threading.Event()
    arm_release = threading.Event(); arm_release.set()
    fcu_pub = node.create_publisher(State, '/mavros/state', 1)
    text_pub = node.create_publisher(StatusText, '/mavros/statustext/recv', 1)
    home_pub = node.create_publisher(HomePosition, '/mavros/home_position/home',
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    origin_pub = node.create_publisher(Mavlink, '/uas1/mavlink_source', 1)
    home_present = [True]
    home_calls = []
    origin_enabled = [True]
    confirm_home = [True]
    current_home_ok = [False]
    origin_latitude = [351348416]
    encoder = dialect.MAVLink(None, srcSystem=1, srcComponent=1)

    def publish_home():
        msg = HomePosition()
        msg.geo.latitude, msg.geo.longitude, msg.geo.altitude = 35.1348416, 129.103808, 41.59
        home_pub.publish(msg)

    def command(request, response):
        assert request.command == 512
        home_calls.append(('query', int(request.param1)))
        if request.param1 == 242. and home_present[0]:
            publish_home()
        if request.param1 == 49. and origin_enabled[0]:
            msg = dialect.MAVLink_gps_global_origin_message(origin_latitude[0], 1291038080, 12345)
            msg.pack(encoder)
            origin_pub.publish(mavlink.convert_to_rosmsg(msg))
        response.success = True
        return response

    def set_home(request, response):
        assert not fcu.armed
        home_calls.append(('set', request.current_gps, request.latitude, request.longitude, request.altitude))
        response.success = not request.current_gps or current_home_ok[0]
        response.result = 0 if response.success else 4
        if response.success and confirm_home[0]:
            home_present[0] = True
            publish_home()
        return response

    node.create_service(CommandLong, '/mavros/cmd/command', command, callback_group=group)
    node.create_service(CommandHome, '/mavros/cmd/set_home', set_home, callback_group=group)
    def change_mode(request, response):
        vehicle_calls.append(('mode', request.custom_mode))
        fcu.mode = request.custom_mode
        response.mode_sent = True
        return response
    def change_arm(request, response):
        vehicle_calls.append(('arm', request.value))
        if request.value:
            arm_entered.set(); arm_release.wait(5)
        if deny_arm[0] and request.value:
            response.success = False
            response.result = 2
            return response
        fcu.armed = request.value
        response.success = True
        return response
    node.create_service(SetMode, '/mavros/set_mode', change_mode, callback_group=group)
    node.create_service(CommandBool, '/mavros/cmd/arming', change_arm, callback_group=group)
    recovery_calls=[]
    def recover_input(request,response):
        recovery_calls.append('recover');response.success=True;response.message='ready';return response
    node.create_service(Trigger,'/external_navigation/reinitialize',recover_input,callback_group=group)
    node.create_service(Trigger,'/navigation/acknowledge_tracking_stop',recover_input,callback_group=group)
    pause_calls=[]
    def set_motion_paused(request,response):
        pause_calls.append(request.data);response.success=True;return response
    node.create_service(SetBool,'/navigation/set_motion_paused',set_motion_paused,callback_group=group)
    planning_blocked = threading.Event()
    planning_entered = threading.Event()
    planning_canceled = threading.Event()
    def plan(handle):
        if planning_blocked.is_set():
            planning_entered.set()
            for _ in range(100):
                if handle.is_cancel_requested:
                    handle.canceled();planning_canceled.set();return ComputePathToPose.Result()
                time.sleep(.05)
        result=ComputePathToPose.Result();result.path.header.frame_id='map'
        p=PoseStamped();p.pose.orientation.w=1.;p.pose.position.x=pos[0];p.pose.position.y=pos[1]
        result.path.poses=[p,handle.request.goal];handle.succeed();return result
    def navigate(handle):
        observed.append(handle.request)
        for _ in range(100 if pause[0] else 3):
            if handle.is_cancel_requested:
                handle.canceled();return NavigateToPose.Result()
            time.sleep(.05)
        p=handle.request.pose.pose
        pos[:]=[p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)]
        handle.succeed();return NavigateToPose.Result()
    a=ActionServer(node,ComputePathToPose,'/compute_path_to_pose',plan,callback_group=group,cancel_callback=lambda _:CancelResponse.ACCEPT)
    b=ActionServer(node,NavigateToPose,'/navigate_to_pose',navigate,callback_group=group,cancel_callback=lambda _:CancelResponse.ACCEPT)
    def through(handle):
        observed.append(handle.request)
        for i in range(160):
            if handle.is_cancel_requested:
                handle.canceled();return NavigateThroughPoses.Result()
            pos[0]+=.005
            time.sleep(.05)
        handle.succeed();return NavigateThroughPoses.Result()
    b_through=ActionServer(node,NavigateThroughPoses,'/navigate_through_poses',through,callback_group=group,cancel_callback=lambda _:CancelResponse.ACCEPT)
    ready=node.create_publisher(Bool,'/navigation/ready',1)
    localization=node.create_publisher(String,'/navigation/localization_state',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    map_pub=node.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    image=node.create_publisher(CompressedImage if transport=='compressed' else RosImage,
                                '/camera/test'+('/compressed' if transport=='compressed' else ''),1)
    odom=node.create_publisher(Odometry,'/odom',1)
    path_pub=node.create_publisher(RosPath,'/plan',1)
    tracking_pub=node.create_publisher(RosPath,'/received_global_plan',1)
    tf=TransformBroadcaster(node)
    grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=80;grid.info.height=80;grid.info.resolution=.1
    grid.info.origin.position.x=-4.;grid.info.origin.position.y=-4.;grid.info.origin.orientation.w=1.;grid.data=[0]*6400
    map_pub.publish(grid)
    camera_on=[True]; odom_on=[True]; position_valid=[True]; ready_on=[True]
    registration_stamp=[1]; localization_session=[uuid.uuid4().hex]
    def publish():
        stamp=node.get_clock().now().to_msg();ready.publish(Bool(data=ready_on[0]))
        localization.publish(String(data=json.dumps({'session_id':localization_session[0],
            'stamp_ns':stamp.sec*1_000_000_000+stamp.nanosec,'position_valid':position_valid[0],
            'last_registration_stamp_ns':registration_stamp[0],
            'position_reason':'' if position_valid[0] else 'waiting_native_localization'})))
        fcu_pub.publish(fcu)
        t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_link';t.header.stamp=stamp
        t.transform.translation.x=pos[0];t.transform.translation.y=pos[1]
        t.transform.rotation.z=math.sin(pos[2]/2);t.transform.rotation.w=math.cos(pos[2]/2);tf.sendTransform(t)
        o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_link';o.pose.pose.orientation.w=1.
        if odom_on[0]:odom.publish(o)
        if camera_on[0]:
            if transport == 'compressed':
                import io
                stream=io.BytesIO(); Image.new('RGB',(30,20),(50,100,200)).save(stream,format='JPEG')
                msg=CompressedImage();msg.header.stamp=stamp;msg.format='jpeg';msg.data=stream.getvalue()
            else:
                msg=RosImage();msg.header.stamp=stamp;msg.height=20;msg.width=30;msg.encoding='rgb8';msg.step=90;msg.data=bytes([50,100,200])*600
            image.publish(msg)
    timer=node.create_timer(.1,publish)
    def publish_path(start, finish, age=0.):
        msg=RosPath();msg.header.frame_id='map'
        msg.header.stamp=rclpy.time.Time(nanoseconds=node.get_clock().now().nanoseconds-round(age*1e9)).to_msg()
        for value in (start, finish):
            p=PoseStamped();p.pose.position.x=value['x'];p.pose.position.y=value['y'];p.pose.orientation.w=1.
            msg.poses.append(p)
        path_pub.publish(msg)
    def publish_tracking(age=.15):
        msg=RosPath();msg.header.frame_id='base_link'
        msg.header.stamp=rclpy.time.Time(nanoseconds=node.get_clock().now().nanoseconds-round(age*1e9)).to_msg()
        for x in (0.,1.):
            p=PoseStamped();p.pose.position.x=x;p.pose.orientation.w=1.;msg.poses.append(p)
        tracking_pub.publish(msg)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()

    async def scenario():
        bridge=RosBridge(config)
        try:
            for _ in range(100):
                if bridge.state.get('ready') and bridge.state.get('map_match') and bridge.state.get('pose'):break
                await asyncio.sleep(.2)
            assert bridge.state.get('map_match'),bridge.state
            assert bridge.state.get('ready')
            # Position validity is independent of motor/mission readiness. A TF
            # rebroadcast alone cannot create native localization in a new run.
            ready_on[0]=False; await asyncio.sleep(.7)
            status=await bridge.call('status')
            assert not status['ready'] and status['pose_valid'] and status['pose']
            position_valid[0]=False; localization_session[0]=uuid.uuid4().hex
            await asyncio.sleep(.3)
            status=await bridge.call('status')
            assert not status['pose_valid'] and status['pose'] is None
            with pytest.raises(RuntimeError,match='현재 위치'):
                await bridge.call('pose')
            position_valid[0]=True; ready_on[0]=True; await asyncio.sleep(.3)
            assert (await bridge.call('pose'))['x']==0.
            await bridge.call('invalidate_position'); await asyncio.sleep(.2)
            assert (await bridge.call('status'))['pose'] is None
            registration_stamp[0]=node.get_clock().now().nanoseconds
            await asyncio.sleep(.3)
            assert (await bridge.call('status'))['pose_valid']
            assert bridge.state['fcu']['mode'] == 'MANUAL'
            fcu.mode = 'MANUAL'  # Initial vehicle identification, no operator change.
            await asyncio.sleep(.5)
            assert (await bridge.call('status'))['control_revision'] == 0
            planning_blocked.set()
            pending=asyncio.create_task(bridge.call('plan',pose={'x':1.,'y':0.,'yaw':0.}))
            assert await asyncio.to_thread(planning_entered.wait,5)
            assert (await bridge.call('status',timeout=2))['ready']
            pending.cancel()
            with pytest.raises(asyncio.CancelledError):
                await pending
            assert await asyncio.to_thread(planning_canceled.wait,3)
            planning_blocked.clear()
            assert await bridge.call('plan',pose={'x':1.,'y':0.,'yaw':0.},timeout=5)
            await asyncio.sleep(.8)
            assert vehicle_calls == []  # Starting/reconnecting the web never arms.
            from campus_mission.runtime import Runtime
            class Supervisor:
                async def status(self): return 'active'
                async def start(self): pytest.fail('must reuse active navigation')
            class Manager:
                active = None
            runtime = Runtime(bridge, Manager(), Supervisor())
            await runtime.prepare()
            await asyncio.wait_for(runtime.task, 25)
            # No extra 500 ms telemetry timer tick or second user approval.
            assert bridge.state['fcu']['armed']
            assert bridge.state['fcu']['mode'] == 'GUIDED'
            assert runtime.snapshot()['phase'] == 'ready', runtime.snapshot()
            assert home_calls == [('query', 242)]
            assert vehicle_calls == [('mode','GUIDED'),('arm',True)]
            await bridge.call('prepare_vehicle', timeout=25)
            assert len(vehicle_calls) == 2  # Already prepared: no repeated command.
            odom_on[0]=False;await asyncio.sleep(2.2)
            status=await bridge.call('status')
            assert not status['stationary'] and status['pose'] is None
            await bridge.call('disarm_vehicle', timeout=25)
            assert not fcu.armed  # Faulty/missing odometry cannot prevent disarm.
            odom_on[0]=True;await asyncio.sleep(.8)
            assert vehicle_calls[-2:] == [('mode','HOLD'),('arm',False)]
            deny_arm[0] = True
            text_pub.publish(StatusText(severity=4, text='PreArm: VisOdom: yaw diff 17.7 deg'))
            for _ in range(20):
                if (await bridge.call('status')).get('prearm_reason'):break
                await asyncio.sleep(.1)
            assert bridge.state['prearm_age'] < 5
            with pytest.raises(RuntimeError,match='yaw diff 17.7'):
                await bridge.call('prepare_vehicle',timeout=25)
            assert not fcu.armed
            text_pub.publish(StatusText(severity=4, text='Arm: AHRS: waiting for home'))
            for _ in range(20):
                if 'waiting for home' in (await bridge.call('status')).get('prearm_reason', ''):
                    break
                await asyncio.sleep(.1)
            with pytest.raises(RuntimeError, match='waiting for home'):
                await bridge.call('prepare_vehicle', timeout=25)
            assert not fcu.armed
            deny_arm[0] = False
            await bridge.call('disarm_vehicle',timeout=25)
            # A cached Home from the earlier preparation cannot hide a missing
            # current Home. Reject current-position mode and use fresh FCU AMSL.
            home_present[0] = False
            start = len(home_calls)
            await bridge.call('prepare_vehicle', timeout=25)
            assert home_calls[start:start+3] == [('query', 242), ('set', True, 0., 0., 0.), ('query', 49)]
            assert home_calls[start+3][:2] == ('set', False)
            # MAVROS CommandHome request fields use float32, including latitude.
            assert home_calls[start+3][2:] == pytest.approx((35.1348416, 129.103808, 12.345), abs=1e-5)
            await bridge.call('disarm_vehicle', timeout=25)
            home_present[0] = False
            origin_enabled[0] = False
            before = len(vehicle_calls)
            with pytest.raises(RuntimeError, match='EKF 기준점을 수신'):
                await bridge.call('prepare_vehicle', timeout=25)
            assert len(vehicle_calls) == before and not fcu.armed
            origin_enabled[0] = True
            origin_latitude[0] = 910000000
            with pytest.raises(RuntimeError, match='좌표가 유효'):
                await bridge.call('prepare_vehicle', timeout=25)
            assert len(vehicle_calls) == before
            origin_latitude[0] = 351348416
            confirm_home[0] = False
            with pytest.raises(RuntimeError, match='확인 응답'):
                await bridge.call('prepare_vehicle', timeout=25)
            assert len(vehicle_calls) == before and not fcu.armed
            confirm_home[0] = True
            current_home_ok[0] = True
            start = len(home_calls)
            await bridge.call('prepare_vehicle', timeout=25)
            assert home_calls[start:] == [('query', 242), ('set', True, 0., 0., 0.)]
            await bridge.call('disarm_vehicle', timeout=25)
            # Cancel before a queued arm, and cancel after the service received
            # arm but before its response. Both must leave no delayed arm.
            request_id=uuid.uuid4().hex
            await bridge.call('cancel_prepare_vehicle',request_id=request_id)
            with pytest.raises(RuntimeError,match='취소'):
                await bridge.call('prepare_vehicle',request_id=request_id)
            assert not fcu.armed
            request_id=uuid.uuid4().hex
            arm_entered.clear(); arm_release.clear()
            preparing=asyncio.create_task(bridge.call('prepare_vehicle',request_id=request_id,timeout=30))
            assert await asyncio.to_thread(arm_entered.wait,10)
            canceling=asyncio.create_task(bridge.call('cancel_prepare_vehicle',request_id=request_id,timeout=30))
            await asyncio.sleep(.2); arm_release.set()
            await asyncio.gather(preparing,return_exceptions=True)
            await canceling
            assert not fcu.armed and fcu.mode=='HOLD'
            # A QGC-like mode change after web arming revokes that request's
            # cleanup permission: cancel must NOT disarm the operator's state.
            revision = (await bridge.call('status'))['control_revision']
            request_id = uuid.uuid4().hex
            await bridge.call('prepare_vehicle', request_id=request_id, control_revision=revision)
            fcu.mode = 'MANUAL'
            await asyncio.sleep(.6)
            before = len(vehicle_calls)
            await bridge.call('cancel_prepare_vehicle', request_id=request_id)
            assert fcu.mode == 'MANUAL' and fcu.armed
            assert len(vehicle_calls) == before
            with pytest.raises(RuntimeError, match='외부에서 변경'):
                await bridge.call('prepare_vehicle', request_id=uuid.uuid4().hex, control_revision=revision)
            assert len(vehicle_calls) == before
            # Manual disarm also invalidates an older queued preparation.
            revision = (await bridge.call('status'))['control_revision']
            fcu.armed = False
            await asyncio.sleep(.6)
            with pytest.raises(RuntimeError, match='외부에서 변경'):
                await bridge.call('prepare_vehicle', request_id=uuid.uuid4().hex, control_revision=revision)
            assert len(vehicle_calls) == before and not fcu.armed
            # A request that found the rover already armed must preserve it.
            await bridge.call('prepare_vehicle')
            request_id=uuid.uuid4().hex
            await bridge.call('prepare_vehicle',request_id=request_id)
            await bridge.call('cancel_prepare_vehicle',request_id=request_id)
            assert fcu.armed and fcu.mode=='GUIDED'
            with pytest.raises(RuntimeError,match='시동 해제'):
                await bridge.call('recover_externalnav',request_id=uuid.uuid4().hex)
            await bridge.call('disarm_vehicle')
            assert (await bridge.call('recover_externalnav',request_id=uuid.uuid4().hex))['success']
            assert (await bridge.call('acknowledge_tracking_stop',request_id=uuid.uuid4().hex))['success']
            assert recovery_calls==['recover','recover']
            target={'x':1.,'y':1.,'yaw':1.2}
            path=await bridge.call('plan',pose=target)
            assert path[-1]['x']==1.
            publish_path({'x':0.,'y':0.},target);await asyncio.sleep(.2)
            assert (await bridge.call('status'))['path']==[]  # Inactive planner previews have no live Goal.
            ident=uuid.uuid4().hex
            with pytest.raises(RuntimeError,match='GUIDED'):
                await bridge.call('navigate',goal_id=ident,pose=target,observation=True)
            await bridge.call('prepare_vehicle')
            await bridge.call('navigate',goal_id=ident,pose=target,observation=True)
            for _ in range(60):
                state=await bridge.call('status')
                if state['navigation']=='succeeded':break
                await asyncio.sleep(.1)
            assert state['navigation']=='succeeded'
            assert 'observation_goal_checker' in Path(observed[-1].behavior_tree).read_text()
            after=time.monotonic();await asyncio.sleep(.8)
            capture=await bridge.call('capture',after=after)
            assert capture['jpeg'] and abs(capture['pose']['yaw']-1.2)<.01
            ident=uuid.uuid4().hex
            await bridge.call('navigate',goal_id=ident,pose=target,poses=[{'x':1.,'y':1.,'yaw':1.2},target],observation=True)
            await asyncio.sleep(.5)
            assert (await bridge.call('status'))['navigation']=='executing'
            assert not (await bridge.call('status'))['external_goal']
            publish_tracking(age=3.);await asyncio.sleep(.2)
            assert (await bridge.call('status'))['tracking_path']==[]  # Preceding goal's acquisition.
            publish_tracking();await asyncio.sleep(.3)
            controller_only=await bridge.call('status')
            assert controller_only['tracking_path'] and controller_only['path']==[]
            publish_path({'x':pos[0],'y':pos[1]}, {'x':-2.,'y':-2.});await asyncio.sleep(.2)
            assert (await bridge.call('status'))['path']==[]  # A late preceding Goal has a different endpoint.
            publish_path({'x':pos[0],'y':pos[1]}, target, age=2.);await asyncio.sleep(.2)
            assert (await bridge.call('status'))['path']==[]  # Old acquisition before the current Goal.
            # A valid Smac endpoint can fall outside the old 0.5 m display gate.
            publish_path({'x':pos[0],'y':pos[1]}, {**target,'x':target['x']+.8});await asyncio.sleep(.2)
            assert (await bridge.call('status'))['path'][-1]['x']==target['x']+.8
            publish_path({'x':pos[0],'y':pos[1]},target);await asyncio.sleep(.2)
            owned_path=await bridge.call('status')
            assert owned_path['path_goal_id']==ident and owned_path['path'][-1]['x']==target['x']
            publish_tracking();await asyncio.sleep(.3)
            tracked=await bridge.call('status')
            assert tracked['tracking_path_goal_id']==ident
            a,b=tracked['tracking_path']
            assert b['x']-a['x']==pytest.approx(math.cos(1.2),abs=1e-5)
            assert b['y']-a['y']==pytest.approx(math.sin(1.2),abs=1e-5)
            assert a['yaw']==pytest.approx(1.2,abs=1e-5)
            assert a['x']==pytest.approx(pos[0],abs=.1)  # Acquisition TF, not today's origin.
            await asyncio.sleep(1.6)
            publish_tracking(age=3.);await asyncio.sleep(.2)
            expired=await bridge.call('status')
            assert expired['tracking_path']==[] and expired['path'] and expired['pose']
            publish_tracking();await asyncio.sleep(.3)
            assert (await bridge.call('status'))['tracking_path']
            after=time.monotonic();await asyncio.sleep(.2)
            moving=await bridge.call('capture_moving',after=after,goal_id=ident)
            assert moving['moving_capture'] and moving['pose'] and moving['jpeg']
            assert hasattr(observed[-1],'poses') and len(observed[-1].poses)==2
            localization_session[0]=uuid.uuid4().hex;await asyncio.sleep(.3)
            assert (await bridge.call('status'))['tracking_path']==[]
            await bridge.call('cancel',goal_id=ident)
            for _ in range(40):
                if (await bridge.call('status'))['navigation']=='canceled':break
                await asyncio.sleep(.1)
            assert (await bridge.call('status'))['path']==[]
            assert (await bridge.call('status'))['tracking_path']==[]
            with pytest.raises(RuntimeError):await bridge.call('capture_moving',after=after,goal_id=ident)
            await asyncio.sleep(.8)
            camera_on[0]=False;await asyncio.sleep(3.3)
            with pytest.raises(RuntimeError,match='영상'):await bridge.call('preview')
            camera_on[0]=True
            pause[0]=True;ident=uuid.uuid4().hex
            await bridge.call('navigate',goal_id=ident,pose=target,observation=False)
            await asyncio.sleep(.3)
            await bridge.call('stop_motion',goal_id=ident)
            assert (await bridge.call('status'))['navigation']=='executing'
            before=len(vehicle_calls)
            await bridge.call('resume_motion',goal_id=ident)
            assert len(vehicle_calls)==before and pause_calls[-2:]==[True,False]
            await bridge.call('disarm_vehicle',timeout=30)  # Explicit stop also cancels active navigation.
            for _ in range(40):
                state=await bridge.call('status')
                if state['navigation']=='canceled':break
                await asyncio.sleep(.1)
            assert state['navigation']=='canceled'
            # A cancellation received before a delayed navigate RPC must win.
            canceled=uuid.uuid4().hex;await bridge.call('cancel',goal_id=canceled)
            with pytest.raises(RuntimeError,match='취소된'):
                await bridge.call('navigate',goal_id=canceled,pose=target,observation=False)
            grid.data[0]=100;map_pub.publish(grid);await asyncio.sleep(.8)
            assert not bridge.state['map_match']
        finally:
            await bridge.close()
    try:
        asyncio.run(scenario())
    finally:
        executor.shutdown(timeout_sec=3);a.destroy();b.destroy();b_through.destroy()
        for n in (node,controller,navigator):n.destroy_node()
        rclpy.shutdown()
