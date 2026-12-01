"""Headless recording of the same verified map/pose/scan data used by the web UI."""
import json
from collections import deque
import logging
import math
import os
import threading
import time
import urllib.request
from functools import lru_cache

import cv2
import gi
gi.require_version('Gst', '1.0')
from gi.repository import Gst
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from .scan_overlay import recent_overlay

W, H = 1280, 720
MAP_FPS = 8
ROUTE, TRACK, LASER = (167, 105, 113), (105, 125, 13), (18, 65, 237)
INK, WHITE = (54, 44, 29), (255, 255, 255)


@lru_cache(maxsize=64)
def label(text, size, color):
    font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', size, index=1)
    left, top, right, bottom = font.getbbox(text)
    mask = Image.new('L', (max(right-left, 1), max(bottom-top, 1)))
    ImageDraw.Draw(mask).text((-left,-top), text, font=font, fill=255)
    return np.array(mask)[:, :, None].astype('float32')/255, np.array(color)


def caption(frame, text, x, y, size=20, color=WHITE):
    alpha, rgb = label(text, size, color)
    h,w = alpha.shape[:2]
    dest = frame[y:y+h,x:x+w]
    if dest.shape[:2] == (h,w):
        dest[:] = dest*(1-alpha) + rgb*alpha


def xy(poses):
    return np.array([(p['x'], p['y']) for p in poses], dtype=float).reshape(-1,2)


class MapView:
    def __init__(self, gray, meta, plan, destination):
        angle = meta['origin'][2]
        c,s = math.cos(angle), math.sin(angle)
        self.axes = np.array([[c,s],[s,-c]])
        self.offset = np.array([0.,float(gray.shape[0])]) - self.axes @ meta['origin'][:2]/meta['resolution']
        self.axes /= meta['resolution']
        if meta.get('rotation_deg') == -90:
            rotate = np.array([[0.,1.],[-1.,0.]])
            self.axes = rotate @ self.axes
            self.offset = rotate @ self.offset + [0,gray.shape[1]]
            gray = cv2.rotate(gray, cv2.ROTATE_90_COUNTERCLOCKWISE)
        self.gray, self.resolution = gray, meta['resolution']
        self.legs = [xy(leg['path']) for leg in plan.get('route',{}).get('legs',[]) if leg.get('path')]
        stops = plan.get('plan',{}).get('stops') or []
        self.goal = xy([stops[-1]['pose']]) if stops else np.empty((0,2))
        self.center = self.background = None
        self.scale = 1.
        self.trail = []
        self.destination = destination
        self.framed_route = False
        self.extent = None
        self.long_route = False
        self.local_scale = None

    def pixels(self, pts):
        return np.asarray(pts).reshape(-1,2) @ self.axes.T + self.offset

    def crop(self, center, scale, w, h):
        matrix = np.array([[scale,0,w/2-center[0]*scale],[0,scale,h/2-center[1]*scale]])
        return cv2.cvtColor(cv2.warpAffine(self.gray, matrix, (w,h), flags=cv2.INTER_NEAREST,
                            borderMode=cv2.BORDER_CONSTANT, borderValue=205), cv2.COLOR_GRAY2BGR)

    def frame_route(self, bounds, has_route):
        pix = self.pixels(bounds)
        low, high = pix.min(axis=0), pix.max(axis=0)
        if self.extent is not None:
            low, high = np.minimum(low,self.extent[0]), np.maximum(high,self.extent[1])
        self.extent = low, high
        size_m = (high-low)*self.resolution
        long_route = max(size_m) >= 60.
        # Reserve space for the inset on long drives so it cannot cover a turn.
        width = W-340 if long_route else W
        if self.center is not None and long_route == self.long_route and not (has_route and not self.framed_route):
            edges = (np.stack((low,high))-self.center)*self.scale + [W/2,(H-66)/2]
            if np.all(edges[0]>=[32,32]) and np.all(edges[1]<=[width-32,H-98]):
                return
        span = (high-low)+10/self.resolution
        self.scale = min((width-90)/span[0], (H-160)/span[1], 32*self.resolution)
        self.center = (low+high)/2 + [(W-width)/(2*self.scale),0]
        self.background = self.crop(self.center,self.scale,W,H-66)
        self.framed_route = has_route
        self.long_route = long_route

    def local_view(self, pos, path, width, height):
        # Fit nearby travel direction and corners independently of trip length.
        position = pos[0]
        candidates = [path] if len(path) else self.legs
        nearby = pos
        if candidates:
            segment = min(candidates,key=lambda leg: np.min(np.linalg.norm(leg-position,axis=1)))
            nearest = int(np.argmin(np.linalg.norm(segment-position,axis=1)))
            ahead = segment[nearest:]
            if np.linalg.norm(ahead[0]-position) <= 4.:
                distances = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(ahead,axis=0),axis=1))]
                look = min(10.,distances[-1])
                end = [np.interp(look,distances,ahead[:,i]) for i in (0,1)]
                nearby = np.vstack([pos,ahead[distances<look],end])
        pixels = self.pixels(nearby)
        low, high = pixels.min(axis=0),pixels.max(axis=0)
        # Keep at least 3 m around the rover and 2 m beyond the upcoming path.
        origin = self.pixels(pos)[0]
        low = np.minimum(low-2/self.resolution,origin-3/self.resolution)
        high = np.maximum(high+2/self.resolution,origin+3/self.resolution)
        fit = min(width/(high-low)[0],height/(high-low)[1],40*self.resolution)
        self.local_scale = fit if self.local_scale is None else min(fit,self.local_scale*1.025)
        return (low+high)/2, self.local_scale

    def render(self, state, stamp):
        pose = state.get('pose')
        path = xy(state.get('path') or [])
        goal = xy([state['goal']]) if state.get('goal') and not len(self.goal) else self.goal
        scan = state.get('scan') or {}
        spotted = pose and 0 <= stamp-scan.get('stamp_ns',0) <= 1_500_000_000
        dots = np.asarray(scan.get('points',[]) if spotted else [], dtype=float).reshape(-1,2)
        pos = xy([pose]) if pose else np.empty((0,2))
        if len(pos) and (not self.trail or np.linalg.norm(pos[0]-self.trail[-1])>.12):
            self.trail.append(pos[0].copy())
        bounds = np.concatenate([pos, goal, path, *self.legs])
        has_route = bool(len(path) or self.legs)
        if len(bounds):
            self.frame_route(bounds,has_route)
        frame = np.full((H,W,3),INK,np.uint8)
        if self.background is not None:
            frame[:H-66] = self.background
            def layers(area, center, scale, radius):
                def project(points):
                    return np.rint((self.pixels(points)-center)*scale+
                                   [area.shape[1]/2,area.shape[0]/2]).astype(np.int32)
                def line(points,color,width):
                    if len(points)>1:
                        cv2.polylines(area,[project(points)],False,color,width,cv2.LINE_AA)
                for leg in self.legs:
                    line(leg,(201,175,178),2)
                line(path,ROUTE,4)
                line(self.trail,TRACK,3)
                if len(goal):
                    pt=tuple(project(goal)[0])
                    cv2.circle(area,pt,9,WHITE,-1,cv2.LINE_AA)
                    cv2.circle(area,pt,7,ROUTE,-1,cv2.LINE_AA)
                for x,y in project(dots):
                    if 0<=x<area.shape[1] and 0<=y<area.shape[0]:
                        cv2.circle(area,(x,y),radius,LASER,-1,cv2.LINE_AA)
                if pose:
                    pt=project(pos)[0]
                    direction=self.axes @ [math.cos(pose['yaw']),math.sin(pose['yaw'])]
                    direction/=np.linalg.norm(direction)
                    side=np.array([-direction[1],direction[0]])
                    arrow=np.rint([pt+direction*12,pt-direction*8+side*7,pt-direction*6,pt-direction*8-side*7]).astype(np.int32)
                    cv2.fillPoly(area,[arrow],INK,cv2.LINE_AA)
                    cv2.polylines(area,[arrow],True,WHITE,2,cv2.LINE_AA)
            layers(frame[:H-66],self.center,self.scale,2)
            if pose:
                iw,ih=304,192
                center,scale=self.local_view(pos,path,iw,ih)
                inset=self.crop(center,scale,iw,ih)
                layers(inset,center,scale,3)
                # Place the inset on the opposite side from the robot.
                robot_x=(self.pixels(pos)[0,0]-self.center[0])*self.scale+W/2
                x=16 if not self.long_route and robot_x>W/2 else W-iw-16
                y=H-ih-84
                cv2.rectangle(frame,(x-2,y-30),(x+iw+1,y+ih+1),INK,-1)
                caption(frame,f'차량 주변 확대  ·  폭 {iw*self.resolution/scale:.0f} m',x+10,y-23,16)
                frame[y:y+ih,x:x+iw]=inset
        caption(frame,self.destination[:24],22,H-49,23)
        for x,color,name in [(375,ROUTE,'계획 경로'),(543,TRACK,'주행 궤적'),(708,LASER,'전방 라이다')]:
            cv2.circle(frame,(x,H-33),6,color,-1,cv2.LINE_AA)
            caption(frame,name,x+14,H-44)
        status = '위치 수신 대기' if not pose else ('라이다 수신 대기' if not spotted else '')
        if status:
            caption(frame,status,1000,H-46,19,(175,212,253))
        return frame


def approved_plan(db, key):
    row = db.execute("SELECT body FROM plan_previews WHERE json_extract(body,'$.request_key')=?",
                     (key.removesuffix('-execute'),)).fetchone()
    return json.loads(row[0]) if row else {}


class MapMovie:
    def __init__(self, folder, fps=MAP_FPS):
        self.fps = fps
        self.path=folder/'지도_경로_라이다_녹화중.mp4.part'
        self.pipeline=Gst.parse_launch(
            'appsrc name=src format=time block=true max-bytes=8388608 '
            f'caps=video/x-raw,format=BGR,width=1280,height=720,framerate={fps}/1 ! videoconvert ! '
            'video/x-raw,format=I420 ! x264enc threads=1 speed-preset=ultrafast tune=zerolatency '
            'bitrate=2300 key-int-max=16 ! h264parse ! mp4mux ! filesink name=file sync=false')
        self.pipeline.get_by_name('file').set_property('location',str(self.path))
        self.src=self.pipeline.get_by_name('src')
        self.bus=self.pipeline.get_bus()
        self.first=self.last=None
        self.frames=0
        self.pipeline.set_state(Gst.State.PLAYING)

    def push(self, image, stamp):
        if self.last is not None and stamp<=self.last:
            return
        error=self.bus.pop_filtered(Gst.MessageType.ERROR)
        if error:
            raise OSError(error.parse_error()[0])
        if self.first is None:
            self.first=stamp
        buf=Gst.Buffer.new_wrapped(image.tobytes())
        buf.pts=buf.dts=stamp-self.first
        buf.duration=Gst.SECOND//self.fps
        if self.src.emit('push-buffer',buf)!=Gst.FlowReturn.OK:
            raise OSError('지도 영상 쓰기 실패')
        self.frames+=1
        self.last=stamp

    def finish(self, result):
        try:
            self.src.emit('end-of-stream')
            message=self.bus.timed_pop_filtered(4*Gst.SECOND,Gst.MessageType.EOS|Gst.MessageType.ERROR)
            if not message or message.type==Gst.MessageType.ERROR:
                raise OSError('지도 영상 마무리 실패')
        finally:
            self.pipeline.set_state(Gst.State.NULL)
        if self.frames:
            self.path.rename(self.path.parent/f'지도_경로_라이다_{result}.mp4')


class LiveMapSensors:
    def __init__(self, node):
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.scans = deque(maxlen=12)
        self.scan_sub = node.create_subscription(LaserScan, '/scan_front', self.scans.append, qos_profile_sensor_data)

    def sample(self, state, now_ns, previous):
        if not state.get('pose'):
            return {**state, 'scan':None}
        try:
            msg = self.buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return {**state, 'pose':None, 'scan':None}
        if not -200_000_000 <= now_ns-Time.from_msg(msg.header.stamp).nanoseconds <= 1_000_000_000:
            return {**state, 'pose':None, 'scan':None}
        q = msg.transform.rotation
        offset = msg.transform.translation
        pose = {'x':offset.x, 'y':offset.y, 'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}
        return {**state, 'pose':pose, 'scan':recent_overlay(self.scans,self.buffer,now_ns,previous)}


class DriveMapRecording(threading.Thread):
    def __init__(self, folder, key, name, plan, sensors):
        super().__init__(daemon=False,name='drive-map-video')
        self.folder,self.key,self.name,self.plan=folder,key,name,plan
        self.sensors = sensors
        self.stop_event=threading.Event()
        self.result='중단'

    def run(self):
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        base='http://127.0.0.1:'+os.environ.get('CAMPUS_WEB_PORT','8080')
        headers={'Authorization':'Bearer '+os.environ.get('CAMPUS_WEB_TOKEN','')}
        def fetch(endpoint):
            with opener.open(urllib.request.Request(base+endpoint,headers=headers),timeout=1.5) as response:
                return response.read()
        movie=view=None
        fingerprint=None
        error=''
        missing=0
        scans=0
        scan_updates=0
        previous_scan=None
        state={}
        next_web=0.
        deadline=time.monotonic()
        try:
            while not self.stop_event.is_set():
                tick=time.monotonic()
                if tick >= next_web:
                    next_web=tick+.5
                    try:
                        state=json.loads(fetch('/api/drive-map'))
                        meta=state['map']
                        if meta['fingerprint']!=fingerprint:
                            image=cv2.imdecode(np.frombuffer(fetch('/api/map.png'),np.uint8),cv2.IMREAD_GRAYSCALE)
                            if image is None:
                                raise ValueError('점유 지도 이미지를 읽을 수 없습니다.')
                            plan=self.plan if self.plan.get('plan',{}).get('map_fingerprint')==meta['fingerprint'] else {}
                            view=MapView(image,meta,plan,self.name)
                            fingerprint=meta['fingerprint']
                        if state.get('request_key')!=self.key:
                            state.update(path=[],goal=None)
                    except (OSError, ValueError, KeyError) as exc:
                        state={}
                        missing+=1
                        error=str(exc)
                stamp=time.time_ns()
                if view:
                    if movie is None:
                        movie=MapMovie(self.folder)
                    snapshot=self.sensors.sample(state,stamp,previous_scan)
                    scan=snapshot.get('scan')
                    movie.push(view.render(snapshot,stamp),stamp)
                    if scan and scan['points']:
                        scans+=1
                        scan_updates+=int(not previous_scan or scan['stamp_ns']!=previous_scan['stamp_ns'])
                    previous_scan=scan
                deadline += 1/MAP_FPS
                if deadline < time.monotonic():
                    deadline=time.monotonic()
                self.stop_event.wait(max(0.,deadline-time.monotonic()))
        except Exception as exc:
            error=str(exc)
            logging.exception('지도 녹화 오류')
        finally:
            if movie:
                try:
                    movie.finish(self.result)
                except Exception as exc:
                    error=str(exc)
            info={'frames':movie.frames if movie else 0,'first_map_ns':movie.first if movie else None,
                  'last_map_ns':movie.last if movie else None,'frames_with_scan':scans,
                  'distinct_scan_frames':scan_updates,'target_fps':MAP_FPS,
                  'missing_snapshots':missing,'last_error':error}
            (self.folder/'지도녹화정보.json').write_text(json.dumps(info,ensure_ascii=False,indent=2))
