"""Capture checkpoints during one continuous Nav2 action, with image-time TF."""
import asyncio
import base64
import json
import math
import time
from .evaluation import record


def near_checkpoint(pose, target, radius=.9):
    return bool(pose) and math.hypot(pose['x']-target['x'],pose['y']-target['y'])<=radius and abs(math.atan2(math.sin(pose['yaw']-target['yaw']),math.cos(pose['yaw']-target['yaw'])))<=.25


def visible_samples(catalog, plan, pose, ids):
    """Re-check coverage at the camera pose measured when this frame was captured."""
    import numpy as np
    from .semantic import map_line_visible

    with catalog.semantic.connect() as db:
        row = db.execute("SELECT value FROM metadata WHERE key='camera_model'").fetchone()
    if not row:
        return set()

    camera = json.loads(row[0])
    camera_to_base = np.asarray(camera['camera_to_base'])
    yaw = pose['yaw']
    optical_yaw = yaw + math.atan2(camera_to_base[1, 2], camera_to_base[0, 2])
    half_fov = min(math.atan(camera['cx'] / camera['fx']),
                   math.atan((camera['width'] - camera['cx']) / camera['fx']))
    dx, dy = camera_to_base[0, 3], camera_to_base[1, 3]
    origin = (pose['x'] + math.cos(yaw)*dx - math.sin(yaw)*dy,
              pose['y'] + math.sin(yaw)*dx + math.cos(yaw)*dy)

    task = plan.get('observation_task', {})
    min_distance = task.get('minimum_camera_distance_m', 1.5)
    max_distance = task.get('max_camera_distance_m', 8)
    visible = set()
    for index in ids:
        target = plan['samples'][index]
        distance = math.dist(origin, target)
        bearing = math.atan2(target[1] - origin[1], target[0] - origin[0]) - optical_yaw
        offset = math.atan2(math.sin(bearing), math.cos(bearing))
        if min_distance <= distance <= max_distance and abs(offset) <= half_fov - .18:
            if map_line_visible(catalog, origin, target):
                visible.add(index)
    return visible


async def capture_checkpoint(manager, mission, checkpoints, captured, photos, state):
    if manager.stop.is_set() or not manager.resume_event.is_set() or not state.get('map_match'):return
    for index,stop in enumerate(checkpoints):
        if index in captured or not near_checkpoint(state.get('pose'),stop['pose'],stop.get('capture_radius_m',.9)):continue
        after=time.monotonic()-.25
        try:photo=await manager.bridge.call('capture_moving',after=after,goal_id=mission['nav_goal_id'],timeout=1.5)
        except (RuntimeError,asyncio.TimeoutError):return
        if manager.stop.is_set() or not manager.resume_event.is_set():return
        if not photo.get('moving_capture') or photo.get('received_at',0)<=after or not near_checkpoint(photo.get('pose'),stop['pose'],stop.get('capture_radius_m',.9)):return
        if photos and photos[-1]['stamp'] >= photo['stamp']:
            return
        ids = visible_samples(manager.catalog, mission['observation_plan'], photo['pose'], stop['sample_ids']) if stop['sample_ids'] else set()
        if ids!=set(stop['sample_ids']):return
        raw=base64.b64decode(photo['jpeg'],validate=True)
        track = mission['observation_plan'].get('capture_track')
        if track:
            try:
                quality = await asyncio.to_thread(clarity,raw)
            except OSError:
                return  # Wait for a decodable frame while still at this point.
        name=f'{mission["id"]}_{len(mission["photos"])}.jpg';(manager.root/name).write_bytes(raw)
        photo.update(file=name,stop_index=index,sample_ids=sorted(ids))
        mission['photos'].append({'file':name,'stamp':photo['stamp'],'pose':photo['pose'],'stop_index':index,'sample_ids':sorted(ids),'moving_capture':True})
        if track:
            first = checkpoints[0]['pose']
            along = math.hypot(stop['pose']['x']-first['x'], stop['pose']['y']-first['y'])
            metadata = {'track_frame':True,'track_percentage':100*along/track['length_m'],'clarity':quality,
                        'track_review':{'percentages':track['review_percentages'],'seconds':track['review_seconds']}}
            mission['photos'][-1].update(metadata)
            photo.update(metadata)
        photos.append(photo);captured.add(index);manager.persist(mission)
        record(manager,'photo_captured',moving_capture=True,stop_index=index,pose=photo['pose'],stamp=photo['stamp'],sample_ids=sorted(ids))
        return

def clarity(jpeg):
    """Rate detail in a small preview; the image retained for reporting stays intact."""
    import io
    import numpy as np
    from PIL import Image
    with Image.open(io.BytesIO(jpeg)) as image:
        image.thumbnail((192,128))
        gray = np.asarray(image.convert('L'),dtype=np.float32)
    if min(gray.shape)<3:
        return 0.
    center = gray[1:-1,1:-1]
    edges = gray[:-2,1:-1]+gray[2:,1:-1]+gray[1:-1,:-2]+gray[1:-1,2:]-4*center
    return float(np.sqrt(np.mean(edges*edges)))


def prioritized_views(ordered, review):
    """Within each requested region prefer a nearby sharp, actually saved image."""
    from .view_selection import MAX_REVIEW_FRAMES, REVIEW_SECONDS
    targets = review['percentages'][:MAX_REVIEW_FRAMES]
    groups = {p:[] for p in targets}
    for entry in ordered:
        photo = entry[1][0]
        p = min(targets,key=lambda target:abs(photo['track_percentage']-target))
        groups[p].append(entry)
    chosen = []
    for target in targets:
        group = groups[target]
        if not group:
            continue
        def distance(entry):
            return abs(entry[1][0]['track_percentage']-target)
        nearest = min(distance(entry) for entry in group)
        # Only compare image detail in the local neighbourhood of the chosen
        # viewpoint. Texture elsewhere on the route is irrelevant.
        near = [entry for entry in group if distance(entry)<=nearest+5.]
        chosen.append(max(near,key=lambda v:(v[1][0].get('clarity',0.),-distance(v))))
    return chosen, min(REVIEW_SECONDS,review['seconds'])
