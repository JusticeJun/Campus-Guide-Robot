"""Record the front camera for approved web drives, outside the vehicle control process."""
from datetime import datetime
import json
from pathlib import Path
import re
import shutil
import sqlite3
import tempfile
import time
from zoneinfo import ZoneInfo

import gi
gi.require_version('Gst', '1.0')
from gi.repository import Gst
import rclpy
from composition_interfaces.srv import LoadNode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from rover_navigation.field_log import MIN_FREE_BYTES
from .drive_map_video import DriveMapRecording, LiveMapSensors, approved_plan


RESULT = {'succeeded': '성공', 'completed': '성공', 'failed': '실패', 'canceled': '취소',
          'interrupted': '중단', 'analysis_failed': '분석실패'}
ROOT = Path.home() / 'Videos/캡스톤_소개영상/원본/자동녹화'
DATABASE = Path.home() / 'ros2_ws/mission_data/missions.sqlite3'
RGB = '/camera/camera/color/image_raw'
VIDEO_TOPIC = RGB + '/drive_video'


def current_drive(db):
    """A mission takes priority once the approved plan has reached the manager."""
    row = db.execute('SELECT body FROM missions ORDER BY rowid DESC LIMIT 1').fetchone()
    if row:
        mission = json.loads(row[0])
        if mission['state'] not in RESULT:
            name = (mission.get('observation_plan') or {}).get('target_name') or mission.get('place_name')
            return mission['request_key'], name or mission['request'].get('place_id') or '주행', mission['created_at']
    for plan_body, state_body in db.execute(
        """SELECT p.body,s.body FROM chat_states s JOIN plan_previews p USING(conversation)
           WHERE s.phase='running' AND json_extract(p.body,'$.approval')='approved'
           AND json_extract(p.body,'$.mission_id') IS NULL ORDER BY s.rowid DESC"""
    ):
        plan, state = json.loads(plan_body), json.loads(state_body)
        key = plan['request_key'] + '-execute'
        if not db.execute('SELECT 1 FROM missions WHERE request_key=?', (key,)).fetchone():
            return key, plan['plan']['target_name'], state['started_at']
    return None


def outcome(db, key):
    row = db.execute('SELECT body FROM missions WHERE request_key=?', (key,)).fetchone()
    if row:
        return RESULT.get(json.loads(row[0])['state'], '중단')
    row = db.execute("""SELECT phase FROM chat_states WHERE json_extract(body,'$.request_key')=?
                        OR json_extract(body,'$.plan_request_key')=? ORDER BY rowid DESC LIMIT 1""",
                     (key.removesuffix('-execute'),) * 2).fetchone()
    return '취소' if row and row[0] == 'canceled' else '출발전종료'


class Clip:
    def __init__(self, root, drive):
        self.key, name, started = drive
        stamp = datetime.fromtimestamp(started, ZoneInfo('Asia/Seoul')).strftime('%Y-%m-%d_%H-%M-%S')
        label = re.sub(r'[^\w가-힣-]+', '_', name).strip('_')[:40] or '주행'
        self.folder = Path(tempfile.mkdtemp(prefix=f'{stamp}_{label}_', dir=root))
        self.path = self.folder / '전방카메라_녹화중.mp4.part'
        self.pipeline = None
        self.first = self.last = None
        self.frames = 0

    def push(self, jpeg, stamp):
        if self.pipeline is None:
            self.pipeline = Gst.parse_launch(
                'appsrc name=video format=time max-bytes=4194304 block=true '
                'caps=image/jpeg,framerate=15/1 ! jpegparse ! jpegdec ! videoconvert ! '
                'video/x-raw,format=I420 ! x264enc threads=1 speed-preset=ultrafast '
                'tune=zerolatency bitrate=6500 key-int-max=30 ! h264parse ! '
                'mp4mux ! filesink name=file sync=false')
            self.pipeline.get_by_name('file').set_property('location', str(self.path))
            self.source = self.pipeline.get_by_name('video')
            self.bus = self.pipeline.get_bus()
            if self.pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise OSError('영상 파일을 열 수 없습니다.')
            self.first = stamp
        if self.last is not None and stamp <= self.last:
            return
        message = self.bus.pop_filtered(Gst.MessageType.ERROR)
        if message:
            raise OSError(str(message.parse_error()[0]))
        buffer = Gst.Buffer.new_wrapped(bytes(jpeg))
        buffer.pts = buffer.dts = stamp - self.first
        buffer.duration = Gst.SECOND // 15
        if self.source.emit('push-buffer', buffer) != Gst.FlowReturn.OK:
            raise OSError('카메라 프레임 저장 실패')
        self.last = stamp
        self.frames += 1

    def finish(self, result, error=''):
        if self.pipeline is not None:
            try:
                self.source.emit('end-of-stream')
                msg = self.bus.timed_pop_filtered(4 * Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR)
                if not msg or msg.type == Gst.MessageType.ERROR:
                    error = error or '영상 파일 마무리 실패'
            finally:
                self.pipeline.set_state(Gst.State.NULL)
        if self.frames and self.path.is_file() and self.path.stat().st_size:
            self.path = self.path.rename(self.folder / f'전방카메라_{result}{"_부분녹화" if error else ""}.mp4')
        else:
            error = error or '저장된 카메라 프레임 없음'
            if self.path.exists():
                self.path.rename(self.folder / '전방카메라_녹화미완료.mp4.part')
        info = dict(request_key=self.key, result=result, frames=self.frames, first_camera_ns=self.first,
                    last_camera_ns=self.last, error=error)
        (self.folder / '녹화정보.json').write_text(json.dumps(info, ensure_ascii=False, indent=2))


class Recorder(Node):
    def __init__(self, db_path=DATABASE, root=ROOT):
        super().__init__('campus_drive_video')
        self.root, self.db_path = root, db_path
        root.mkdir(parents=True, exist_ok=True)
        # The systemd unit has one writer. Preserve incomplete Matroska clips
        # left by a power cut under a name that does not imply an active drive.
        for partial in root.glob('*/전방카메라_녹화중.mkv'):
            partial.rename(partial.with_name('전방카메라_중단.mkv'))
        self.db = self.clip = self.sub = self.pending = None
        self.map_recording = None
        self.map_sensors = LiveMapSensors(self)
        self.camera_error = ''
        self.skipped = None
        self.next_load = self.next_space = 0.
        self.loader = self.create_client(LoadNode, '/camera_vo_container/_container/load_node')
        self.create_timer(.25, self.poll)

    def attach_camera(self):
        if self.count_publishers(VIDEO_TOPIC) or time.monotonic() < self.next_load:
            return
        if self.pending and not self.pending.done():
            if time.monotonic() < self.load_deadline:
                return
            self.loader.remove_pending_request(self.pending)
        if not self.loader.service_is_ready():
            return
        req = LoadNode.Request()
        req.package_name, req.plugin_name = 'rover_camera', 'rover_camera::CompressedPreview'
        req.node_name, req.node_namespace = 'drive_video_encoder', '/camera'
        req.parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in
                          [('image_topic', RGB), ('compressed_topic', VIDEO_TOPIC),
                           ('max_rate_hz', 15.), ('jpeg_quality', 85)]]
        req.extra_arguments = [Parameter('use_intra_process_comms', value=True).to_parameter_msg()]
        self.pending = self.loader.call_async(req)
        self.next_load = time.monotonic() + 3.
        self.load_deadline = time.monotonic() + 10.

    def poll(self):
        try:
            if self.db is None:
                if not self.db_path.is_file():
                    return
                self.db = sqlite3.connect(self.db_path.as_uri() + '?mode=ro', uri=True, timeout=.1)
            with self.db:
                self.db.execute('BEGIN')
                drive = current_drive(self.db)
                key = drive[0] if drive else None
                result = outcome(self.db, self.clip.key) if self.clip and key != self.clip.key else None
            if result:
                self.close_clip(result)
            if not drive:
                self.skipped = None
                return
            if key == self.skipped:
                return
            if self.clip is None:
                self.clip = Clip(self.root, drive)
                self.camera_error = ''
                self.map_recording = DriveMapRecording(self.clip.folder, key, drive[1], approved_plan(self.db, key), self.map_sensors)
                self.map_recording.start()
                self.sub = self.create_subscription(CompressedImage, VIDEO_TOPIC, self.frame, qos_profile_sensor_data)
                self.get_logger().info(f'주행 영상 저장 위치 {self.clip.folder}')
            if time.monotonic() >= self.next_space:
                self.next_space = time.monotonic() + 2.
                if shutil.disk_usage(self.root).free < MIN_FREE_BYTES:
                    raise OSError('디스크 여유 공간 5 GiB 미만')
            self.attach_camera()
        except sqlite3.Error as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=10.)
        except OSError as exc:
            self.fail(str(exc))

    def frame(self, msg):
        if self.clip and not self.camera_error:
            try:
                stamp = msg.header.stamp
                self.clip.push(msg.data, stamp.sec * 10**9 + stamp.nanosec)
            except Exception as exc:
                self.camera_error = str(exc)
                self.get_logger().error(self.camera_error)

    def fail(self, reason):
        self.get_logger().error(reason, throttle_duration_sec=5.)
        if self.clip:
            self.skipped = self.clip.key
            self.close_clip('녹화중단', reason)

    def close_clip(self, result, error=''):
        if self.map_recording is not None:
            self.map_recording.result = result
            self.map_recording.stop_event.set()
            self.map_recording = None
        if self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None
        clip, self.clip = self.clip, None
        if clip:
            clip.finish(result, error or self.camera_error)


def main():
    Gst.init(None)
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close_clip('중단')
        if node.db is not None:
            node.db.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
