"""Isolated static-map Nav2 planner. No navigator, controller, sensors or vehicle nodes."""
import json,math,os,subprocess,sys,time
from pathlib import Path
from types import SimpleNamespace
import cv2
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped,TransformStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from lifecycle_msgs.srv import ChangeState
from tf2_ros import StaticTransformBroadcaster
from .catalog import Catalog


def main():
    began=time.monotonic();timings={}
    request_path=Path(sys.argv[1]);request=json.loads(request_path.read_text());folder=request_path.parent
    source=Path(__file__).resolve().parents[3]/'rover_navigation'
    sys.path.insert(0,str(source))
    from rover_navigation.lidar_navigation import configure_navigation_planning
    from rover_navigation.static_clearance_node import buffered_cells
    from rover_navigation.path_validation import path_is_clear,shared_footprint
    c=Catalog(request['map_yaml'],request['places_file'],render_assets=False)
    if c.fingerprint!=request['map_fingerprint']:raise ValueError('미리보기 요청 이후 지도가 변경되었습니다.')
    if abs(c.origin[2])>1e-8:raise ValueError('회전된 occupancy 원점은 경로 미리보기에서 지원하지 않습니다.')
    conf=yaml.safe_load((source/'config/nav2_rtab.yaml').read_text())
    configure_navigation_planning(conf,lidar_obstacles=True,needs_route=False)
    footprint,padding=shared_footprint(conf)
    cost=conf['global_costmap']['global_costmap']['ros__parameters']
    cost['plugins']=['static_layer','inflation_layer'];cost['route_layer']['enabled']=False
    cost['static_layer']['map_topic']='/preview_static_map'
    conf['planner_server']['ros__parameters']['GridBased']['unlimited_preview'] = True
    snapshot = request.get('snapshot')
    snapshot_bytes = None
    if snapshot is not None:
        origin = snapshot['origin']
        if (snapshot['frame'] != 'map' or snapshot['width'] != c.width or snapshot['height'] != c.height
                or snapshot['resolution'] != float(np.float32(c.resolution))
                or abs(origin['x']-c.origin[0]) > 1e-6 or abs(origin['y']-c.origin[1]) > 1e-6
                or abs(origin['yaw']) > 1e-8):
            raise ValueError('실시간 비용 지도와 목적지 지도의 좌표가 일치하지 않습니다.')
        snapshot_path = folder/'live.costmap'
        snapshot_bytes = snapshot_path.read_bytes()
        if len(snapshot_bytes) != c.width*c.height:
            raise ValueError('실시간 비용 지도 수신이 불완전합니다.')
        cost['plugins'].append('preview_snapshot')
        cost['preview_snapshot'] = {'plugin':'ackermann_planner/PreviewSnapshot','path':str(snapshot_path),
                                    'width':c.width,'height':c.height}
    params=folder/'planner.yaml';params.write_text(yaml.safe_dump({'planner_server':conf['planner_server'],'global_costmap':conf['global_costmap']}))
    raw=np.flipud(c.occupancy).astype('i1')
    cells=buffered_cells(raw.ravel(),c.width,c.height,c.resolution,0)
    timings['map_load_s']=time.monotonic()-began
    rclpy.init();node=Node('campus_preview_only')
    proc=None;log=(folder/'planner.log').open('w')
    result={'status':'failed','legs':[],'planner':'GuardedHybrid / Smac Hybrid','static_only':snapshot is None,
            'map_fingerprint':c.fingerprint,'footprint':footprint,'padding_m':padding,'message':''}
    def wait(f,seconds=20):
        end = None if seconds is None else time.monotonic()+seconds
        while not f.done() and (end is None or time.monotonic()<end):
            if proc and proc.poll() is not None:
                raise RuntimeError('경로 계산기가 종료되어 경로 유무를 확인하지 못했습니다.')
            rclpy.spin_once(node,timeout_sec=.1)
        if not f.done():raise RuntimeError('경로 계산 응답 시간이 초과됐습니다.')
        return f.result()
    def pose(p):
        s=PoseStamped();s.header.frame_id='map';s.header.stamp=node.get_clock().now().to_msg()
        s.pose.position.x=float(p['x']);s.pose.position.y=float(p['y'])
        s.pose.orientation.z=math.sin(p['yaw']/2);s.pose.orientation.w=math.cos(p['yaw']/2)
        return s
    try:
        pub=node.create_publisher(OccupancyGrid,'/preview_static_map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        grid=OccupancyGrid();grid.header.frame_id='map';grid.info.resolution=float(c.resolution)
        grid.info.width=c.width;grid.info.height=c.height;grid.info.origin.position.x=float(c.origin[0]);grid.info.origin.position.y=float(c.origin[1]);grid.info.origin.orientation.w=1.
        grid.data.frombytes(cells)
        guard=SimpleNamespace(info=grid.info,data=np.asarray(cells).reshape(c.height,c.width))
        if snapshot_bytes is not None:
            live = np.frombuffer(snapshot_bytes,dtype=np.uint8).reshape(c.height,c.width)
            guard.data = np.where(live >= 254, 100, guard.data).astype(np.int8)
        start=request['start'];goals=[s['pose'] for s in request['stops']]
        if not path_is_clear([pose(start)],guard,footprint,padding):raise ValueError('경로 출발점이 장애물·미확인 영역과 가깝습니다. 지도에서 다시 지정하세요.')
        tf=StaticTransformBroadcaster(node);t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_link';t.transform.translation.x=float(start['x']);t.transform.translation.y=float(start['y']);t.transform.rotation.z=math.sin(start['yaw']/2);t.transform.rotation.w=math.cos(start['yaw']/2);tf.sendTransform(t)
        # Wait for the inflated map's first completed update. A lifecycle
        # transition alone can finish while the full-size map is in transit.
        # ROS serializes resolution as float32; the local Python setter keeps
        # the original double until the grid crosses DDS.
        resolution = float(np.float32(grid.info.resolution))
        column = math.floor((start['x'] - grid.info.origin.position.x) / resolution)
        row = math.floor((start['y'] - grid.info.origin.position.y) / resolution)

        def map_ready(msg):
            info = msg.metadata
            return (msg.header.frame_id == 'map' and info.size_x == grid.info.width
                    and info.size_y == grid.info.height and info.resolution == resolution
                    and abs(info.origin.position.x - grid.info.origin.position.x) < 1e-7
                    and abs(info.origin.position.y - grid.info.origin.position.y) < 1e-7
                    and 0 <= column < info.size_x and 0 <= row < info.size_y
                    and len(msg.data) == info.size_x * info.size_y
                    and (snapshot_bytes is None or msg.data.tobytes() == snapshot_bytes)
                    and msg.data[row * info.size_x + column] != 255)

        master = node.create_client(GetCostmap, '/global_costmap/get_costmap')
        proc=subprocess.Popen(['/opt/ros/humble/lib/nav2_planner/planner_server','--ros-args','--params-file',str(params)],stdout=log,stderr=subprocess.STDOUT)
        client=node.create_client(ChangeState,'/planner_server/change_state')
        if not client.wait_for_service(timeout_sec=15):raise RuntimeError('분리된 정적 경로 계산기를 시작하지 못했습니다.')
        pub.publish(grid)
        for transition in (1,3):
            change=ChangeState.Request();change.transition.id=transition
            if not wait(client.call_async(change),90).success:raise RuntimeError('정적 경로 계산기를 활성화하지 못했습니다.')
        action=ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
        if not action.wait_for_server(timeout_sec=10):raise RuntimeError('경로 계산 서버 응답이 없습니다.')
        if not master.wait_for_service(timeout_sec=10):
            raise RuntimeError('정적 경로 계산기의 비용 지도를 확인하지 못했습니다.')
        deadline = time.monotonic() + 20
        while not map_ready(wait(master.call_async(GetCostmap.Request()), deadline-time.monotonic()).map):
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic() >= deadline:
                raise RuntimeError('정적 경로 계산기의 지도 갱신 시간이 초과됐습니다.')
        timings['planner_ready_s']=time.monotonic()-began
        # Only disconnected known free space proves absence of a route.
        # An unproductive heading search alone cannot prove physical impossibility.
        reachable = (guard.data == 0).astype(np.uint8)
        cv2.floodFill(reachable, None, (column,row), 2, flags=8)
        for index,target in enumerate(goals):
            if not path_is_clear([pose(target)],guard,footprint,padding):raise ValueError(f'{index+1}번 촬영점의 차량 자세가 차체 여유 검사를 통과하지 못했습니다.')
            col = math.floor((target['x']-c.origin[0])/resolution)
            r = math.floor((target['y']-c.origin[1])/resolution)
            if reachable[r,col] != 2:
                raise ValueError(f'{index+1}번 목적지와 출발점 사이에 연결된 통행 공간이 없습니다.')
            goal=ComputePathToPose.Goal();goal.start=pose(start);goal.goal=pose(target);goal.use_start=True;goal.planner_id='GridBased'
            handle=wait(action.send_goal_async(goal),10)
            if not handle.accepted:raise ValueError(f'{index+1}번 촬영점의 경로 요청이 거절됐습니다.')
            response=wait(handle.get_result_async(),None);path=response.result.path.poses
            if response.status!=4 or not path:raise ValueError(f'{index+1}번 촬영점까지 탐색을 마쳤지만 차량 조건을 만족하는 경로를 확인하지 못했습니다.')
            points=[{'x':p.pose.position.x,'y':p.pose.position.y,'yaw':2*math.atan2(p.pose.orientation.z,p.pose.orientation.w)} for p in path]
            first=points[0]
            start_yaw_error=math.atan2(math.sin(first['yaw']-start['yaw']),math.cos(first['yaw']-start['yaw']))
            if math.hypot(first['x']-start['x'],first['y']-start['y'])>.25 or abs(start_yaw_error)>.12:raise ValueError('경로가 지정한 출발 위치·방향에서 시작하지 않습니다.')
            last=points[-1];dyaw=math.atan2(math.sin(last['yaw']-target['yaw']),math.cos(last['yaw']-target['yaw']))
            if math.hypot(last['x']-target['x'],last['y']-target['y'])>.25 or abs(dyaw)>.12:raise ValueError(f'{index+1}번 촬영점의 도착 위치·방향 조건을 만족하지 못했습니다.')
            timings['path_received_s']=time.monotonic()-began
            if not path_is_clear(path,guard,footprint,padding):raise ValueError(f'{index+1}번 구간이 연속 차체 여유 검사를 통과하지 못했습니다.')
            length=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(points,points[1:]))
            result['legs'].append({'stop':index+1,'path':points,'length_m':length});start=target
        result.update(status='planned',message=('실시간 비용 지도' if snapshot is not None else '정적 지도')+
                      '에서 모든 구간의 경로·차체 여유를 확인했습니다.')
    except Exception as error:
        result.update(message=str(error),failed_stop=len(result['legs'])+1)
    finally:
        result['timings']={**timings,'total_s':time.monotonic()-began}
        (folder/'result.json').write_text(json.dumps(result,ensure_ascii=False))
        if proc and proc.poll() is None:
            proc.terminate()
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
        node.destroy_node();rclpy.shutdown();log.close()

if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        # Configuration or snapshot validation can fail before ROS initializes.
        result_file = Path(sys.argv[1]).parent/'result.json'
        result_file.write_text(json.dumps({'status':'failed','legs':[],
            'message':f'경로 계산을 시작하지 못했습니다. {error}'},ensure_ascii=False))
        raise
