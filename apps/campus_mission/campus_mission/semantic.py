"""Versioned map-frame semantics. Display artwork is never a metric authority.

Geometry is immutable per revision; visual labels, metric verification and live
observations are deliberately separate. No model output directly becomes a goal.
"""
from contextlib import contextmanager
import hashlib
import json
import math
from pathlib import Path
import re
import sqlite3
import threading
import time
from types import SimpleNamespace
from typing import Literal

import numpy as np
import yaml
from shapely.geometry import Point, LineString, Polygon
from shapely.validation import explain_validity
from pydantic import BaseModel, ConfigDict, Field, model_validator
from .catalog import Pose
from .semantic_relevance import EXCLUDED, mission_relevant


class Geometry(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    type: Literal['Point', 'LineString', 'Polygon']
    points: list[tuple[float, float]] = Field(min_length=1, max_length=256)

    @model_validator(mode='after')
    def topology(self):
        p = self.points
        if self.type == 'Point':
            if len(p) != 1:
                raise ValueError('Point는 좌표 하나입니다.')
            return self
        if len(p) < (4 if self.type == 'Polygon' else 2):
            raise ValueError('경계 좌표가 부족합니다.')
        if self.type == 'Polygon' and p[0] != p[-1]:
            raise ValueError('폴리곤은 첫 점과 끝 점이 같아야 합니다.')
        shape = Polygon(p) if self.type == 'Polygon' else LineString(p)
        if not shape.is_valid or not shape.is_simple:
            raise ValueError('경계가 자기 교차하거나 유효하지 않습니다: '+explain_validity(shape))
        if any(math.dist(a,b)<.001 for a,b in zip(p,p[1:])):
            raise ValueError('중복 경계점입니다.')
        if self.type=='Polygon' and shape.area<.01:
            raise ValueError('폴리곤 면적이 너무 작습니다.')
        return self


def inside(point, polygon):
    return Polygon(polygon).contains(Point(point))


class Evidence(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    source: str = Field(min_length=1, max_length=1000)
    node_id: int | None = Field(default=None, gt=0)
    image_sha256: str = Field(default='', pattern=r'^([a-f0-9]{64})?$')
    # Historical image evidence, never a current door/parking status.
    description: str = Field(default='', max_length=1000)
    method: Literal['rgb_review', 'rgbd_multiview', 'survey', 'display_prior', 'user_description', 'official_document']


class Feature(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    id: str = Field(pattern=r'^sem_[a-z0-9_]{1,58}$')
    name: str = Field(min_length=1, max_length=100)
    # Open taxonomy: new facilities do not require a schema/code migration.
    kind: str = Field(pattern=r'^[a-z][a-z0-9_]{0,59}$')
    aliases: list[str] = Field(default_factory=list, max_length=30)
    parent_id: str = ''
    connects_to: list[str] = Field(default_factory=list, max_length=10)
    geometry: Geometry | None = None
    geometry_scope: Literal['object', 'observed_surface'] = 'object'
    status: Literal['draft','verified','rejected'] = 'draft'
    uncertainty_m: float | None = Field(default=None, ge=0, le=1000)
    evidence: list[Evidence] = Field(default_factory=list, max_length=100)
    notes: str = Field(default='', max_length=2000)
    revision: int = Field(default=0, ge=0)

    @model_validator(mode='after')
    def metric_evidence(self):
        if self.status == 'verified':
            if self.geometry is None or self.uncertainty_m is None or self.uncertainty_m > .5:
                raise ValueError('검증 객체에는 0.5m 이하 위치 불확실성과 경계가 필요합니다.')
            metric = [e for e in self.evidence if e.method == 'rgbd_multiview' and e.node_id and e.image_sha256]
            if len({e.node_id for e in metric}) < 2 and not any(e.method == 'survey' for e in self.evidence):
                raise ValueError('독립 RGB-D 프레임 2개 이상 또는 실측 근거가 필요합니다.')
        return self


class SemanticStore:
    def __init__(self, catalog):
        self.catalog = catalog
        profile_path = catalog.map_yaml.parent/'profile.yaml'
        profile = (yaml.safe_load(profile_path.read_text()) or {}) if profile_path.exists() else {}
        configured = profile.get('semantic_database')
        if configured is not None:
            if not isinstance(configured, str) or not configured.strip():
                raise ValueError('profile.yaml의 semantic_database 경로가 올바르지 않습니다.')
            self.path = (profile_path.parent/Path(configured).expanduser()).resolve()
            # A typo or an unpublished map must not silently create an empty map.
            if not self.path.is_file():
                raise ValueError('설정된 의미지도가 없습니다. 지도 갱신을 먼저 완료해 주세요.')
        else:
            legacy = catalog.map_yaml.parent/'semantic.sqlite3'
            self.path = legacy if legacy.exists() else catalog.map_yaml.parent/'semantic'/'semantic.sqlite3'
            self.path.parent.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        with self.connect() as db:
            db.executescript('''
                CREATE TABLE IF NOT EXISTS metadata (key TEXT PRIMARY KEY, value TEXT NOT NULL);
                CREATE TABLE IF NOT EXISTS features (id TEXT PRIMARY KEY, revision INTEGER NOT NULL, body TEXT NOT NULL);
                CREATE TABLE IF NOT EXISTS revisions (id TEXT, revision INTEGER, body TEXT, created REAL, PRIMARY KEY(id,revision));
                CREATE TABLE IF NOT EXISTS frames (node_id INTEGER PRIMARY KEY, stamp REAL, pose TEXT, image_sha256 TEXT, has_depth INTEGER, label_state TEXT DEFAULT 'pending');
                CREATE TABLE IF NOT EXISTS frame_labels (node_id INTEGER, producer TEXT, body TEXT, created REAL, PRIMARY KEY(node_id,producer));
                CREATE TABLE IF NOT EXISTS measurement_anchors (feature_id TEXT PRIMARY KEY, body TEXT NOT NULL);
            ''')
            meta = dict(db.execute('SELECT key,value FROM metadata'))
            if meta and (meta.get('map_fingerprint') != catalog.fingerprint or meta.get('schema') != '1'):
                raise ValueError('시맨틱 DB와 현재 지도가 다릅니다. 재정합·검증이 필요합니다.')
            if meta.get('source_db') and profile.get('database'):
                selected_source = (profile_path.parent/Path(profile['database']).expanduser()).resolve()
                if selected_source != Path(meta['source_db']).resolve():
                    raise ValueError('마스터 DB 연결이 바뀌었습니다. 의미지도 재정합·검증이 필요합니다.')
            if meta.get('source_db') and meta.get('source_pose_hash'):
                source=sqlite3.connect(Path(meta['source_db']).as_uri()+'?mode=ro',uri=True)
                try:
                    ids,poses=source.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
                    if hashlib.sha256(ids+poses).hexdigest()!=meta['source_pose_hash']:
                        raise ValueError('RTAB 최적화 그래프가 변경되었습니다. 의미 좌표 재정합이 필요합니다.')
                finally:
                    source.close()
            for k,v in {'schema':'1','frame_id':'map','map_fingerprint':catalog.fingerprint}.items():
                db.execute('INSERT OR IGNORE INTO metadata VALUES (?,?)',(k,v))

    @contextmanager
    def connect(self):
        # Each call owns its connection; safe in FastAPI worker threads.
        db = sqlite3.connect(self.path, timeout=20)
        try:
            with db:
                yield db
        finally:
            db.close()

    def features(self):
        with self.connect() as db:
            return [Feature.model_validate_json(r[0]) for r in db.execute('SELECT body FROM features ORDER BY id')]

    def save(self, f):
        if f.kind in EXCLUDED and f.status != 'rejected':
            raise ValueError('임무 대상이나 접근 구조에 해당하지 않는 항목입니다.')
        with self.lock, self.connect() as db:
            db.execute('BEGIN IMMEDIATE')
            row = db.execute('SELECT revision FROM features WHERE id=?',(f.id,)).fetchone()
            if f.revision != (row[0] if row else 0):
                raise ValueError('다른 편집으로 경계 버전이 바뀌었습니다. 다시 불러오세요.')
            if f.parent_id == f.id or f.id in f.connects_to:
                raise ValueError('자기 자신에 대한 공간 관계입니다.')
            for related in ([f.parent_id] if f.parent_id else []) + f.connects_to:
                if not db.execute('SELECT 1 FROM features WHERE id=?',(related,)).fetchone():
                    raise ValueError('공간 관계의 대상이 없습니다: '+related)
            if f.status == 'verified':
                for e in f.evidence:
                    if e.method != 'rgbd_multiview':
                        continue
                    r = db.execute('SELECT image_sha256,has_depth FROM frames WHERE node_id=?',(e.node_id,)).fetchone()
                    if not r or r != (e.image_sha256, 1):
                        raise ValueError('RGB-D 근거가 현재 DB 프레임과 일치하지 않습니다.')
            if f.status=='verified' and f.geometry.type=='Polygon' and f.kind in ('building','parking','cafe'):
                shape=Polygon(f.geometry.points)
                for (body,) in db.execute('SELECT body FROM features WHERE id!=?',(f.id,)):
                    other=Feature.model_validate_json(body)
                    if other.status=='verified' and other.kind in ('building','parking','cafe') and other.geometry.type=='Polygon':
                        if shape.intersection(Polygon(other.geometry.points)).area>.01:
                            raise ValueError('검증된 건물·주차장 경계가 겹칩니다: '+other.name)
            updated = f.model_copy(update={'revision':f.revision+1})
            body = updated.model_dump_json()
            db.execute('INSERT OR REPLACE INTO features VALUES (?,?,?)',(f.id,updated.revision,body))
            db.execute('INSERT INTO revisions VALUES (?,?,?,?)',(f.id,updated.revision,body,time.time()))
            return updated

    def describe(self):
        fs = self.features()
        with self.connect() as db:
            frames = db.execute('SELECT count(*) FROM frames').fetchone()[0]
            states = dict(db.execute('SELECT label_state,count(*) FROM frames GROUP BY label_state'))
        return {'frame_id':'map','map_fingerprint':self.catalog.fingerprint,
                'features':[f.model_dump() for f in fs], 'frames':frames,'label_states':states,
                'verified':sum(f.status=='verified' for f in fs)}

    def targets(self):
        features = [f for f in self.features() if mission_relevant(f)]
        verified_children = {}
        for f in features:
            if f.parent_id and f.status == 'verified' and f.geometry:
                counts = verified_children.setdefault(f.parent_id, {})
                counts[f.kind] = counts.get(f.kind, 0) + 1
        return [SimpleNamespace(
            id=f.id, name=f.name, aliases=f.aliases, category=f.kind,
            tasks=['navigate','photograph','inspect'], parent_id=f.parent_id, connects_to=f.connects_to,
            geometry_type=f.geometry.type if f.geometry else '', geometry_status=f.status,
            verified_child_kinds=verified_children.get(f.id, {})) for f in features]

    def resolve(self, text):
        from .semantic_vocabulary import named_features, requested_kind
        clean = re.sub(r'\s+','',text).casefold()
        all_features = self.features()
        if any(not mission_relevant(f) for f in named_features(text, all_features)):
            return {'status':'clarify','message':'임무 대상으로 등록된 시설이나 구간을 지정해 주세요.','candidates':[]}
        fs = [f for f in all_features if mission_relevant(f)]
        anchors = named_features(text, fs)
        if '사이' in clean and len(anchors)==2:
            return {'status':'resolved','target_id':anchors[0].id,'name':anchors[0].name}
        # Preserve the anchor for the spatial compiler instead of discarding
        # surrounding/directional qualifiers while selecting a child.
        if len(anchors)==1 and re.search(r'주변|둘레|근처|인근|경계|외곽|따라|[동서남북](쪽|측|편)',clean):
            return {'status':'resolved','target_id':anchors[0].id,'name':anchors[0].name}
        if re.search(r'좌측|우측|왼쪽|오른쪽|왼문|오른문', clean):
            parents={f.id for f in fs if re.sub(r'\s+','',f.name) in clean}
            choices=[f for f in fs if f.kind=='entrance' and (not parents or f.parent_id in parents)]
            message=(choices[0].name+'를 말씀하시나요?' if len(choices)==1 else
                     '바라보는 방향에 따라 좌우가 달라집니다. 어느 장소와 연결된 출입구인가요?')
            return {'status':'clarify','message':message,
                    'candidates':[{'id':f.id,'name':f.name} for f in choices]}
        hits = []
        for f in fs:
            length = max([len(re.sub(r'\s+','',a)) for a in [f.name,*f.aliases]
                          if a and re.sub(r'\s+','',a).casefold() in clean] or [0])
            if length:
                hits.append((length,f))
        if hits:
            best = max(n for n,f in hits)
            found = [f for n,f in hits if n==best]
            if len(found)==1:
                f=found[0]
                # Never silently reduce a requested subfeature to its parent.
                remainder=clean
                for alias in sorted([f.name,*f.aliases],key=len,reverse=True):
                    remainder=remainder.replace(re.sub(r'\s+','',alias).casefold(),'')
                desired = ('entrance' if re.search(r'문이|문을|문쪽|영업',remainder) else requested_kind(remainder))
                if desired and f.kind != desired:
                    found=[x for x in fs if x.parent_id==f.id and x.kind==desired]
                    if len(found)==1:
                        return {'status':'resolved','target_id':found[0].id,'name':found[0].name}
                else:
                    return {'status':'resolved','target_id':f.id,'name':f.name}
        else:
            found = [f for f in fs if f.kind==requested_kind(text)]
            if len(found)==1:
                return {'status':'resolved','target_id':found[0].id,'name':found[0].name}
        if re.search(r'입구|출입',clean) and found and all(f.kind!='entrance' for f in found):
            parent_ids={f.id for f in found}
            found=[f for f in fs if f.kind=='entrance' and f.parent_id in parent_ids]
        return {'status':'clarify','message':'관찰할 장소를 구체적으로 선택해 주세요.',
                'candidates':[{'id':f.id,'name':f.name} for f in found]}


def map_line_visible(catalog, origin, target, terminal_tolerance=0.):
    """Check a camera sightline against the occupancy grid at its native resolution."""
    distance=math.dist(origin,target)
    if not 1.5<=distance<=8:
        return False
    # A measured wall/door endpoint can lie inside its occupied surface.
    # Only a terminal occupied run within the measured uncertainty is
    # accepted; unknown cells and earlier occluders always veto visibility.
    steps=max(2,math.ceil(distance/(catalog.resolution*.5)))
    a=np.linspace(origin,target,steps+1)
    dx,dy=a[:,0]-catalog.origin[0],a[:,1]-catalog.origin[1]
    ca,sa=math.cos(catalog.origin[2]),math.sin(catalog.origin[2])
    u=np.floor((ca*dx+sa*dy)/catalog.resolution).astype(int)
    v=catalog.height-1-np.floor((-sa*dx+ca*dy)/catalog.resolution).astype(int)
    valid=(u>=0)&(v>=0)&(u<catalog.width)&(v<catalog.height)
    if not valid.all():return False
    values=catalog.occupancy[v,u]
    if np.any(values<0):return False
    blocked=np.flatnonzero(values>0)
    if not len(blocked):return True
    if terminal_tolerance<=0 or values[-1]<=0:return False
    first=blocked[0]
    return bool(np.all(values[first:]>0) and math.dist(a[first],target)<=min(.35,terminal_tolerance))


class ObservationPlanner:
    """Conservative static feasibility, followed by real Nav2 per-stop checks.

    Coverage is geometric sample coverage, never proof of camera visibility or
    parking vacancy. Unknown cells occlude; target endpoints may be occupied.
    """
    def __init__(self, catalog):
        self.catalog = catalog
        self.store = catalog.semantic
        self.clearance = getattr(catalog,'_semantic_clearance',None)
        self.solid_regions=[Polygon(f.geometry.points).buffer(.76) for f in self.store.features()
                            if f.status=='verified' and f.kind in ('building','cafe') and f.geometry.type=='Polygon']

    def samples(self, geometry):
        points = geometry.points
        if geometry.type == 'Point':
            return list(points)
        result = []
        for a,b in zip(points,points[1:]):
            n=max(1,math.ceil(math.dist(a,b)/1.5))
            result.extend((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n) for i in range(n))
        if geometry.type == 'LineString':
            result.append(points[-1])
        else:
            xs,ys=zip(*points)
            # Bound work before constructing any grid.
            if (max(xs)-min(xs))*(max(ys)-min(ys)) > 20000:
                raise ValueError('관찰 구역을 더 작은 구간으로 나누어 주세요.')
            for x in np.arange(min(xs)+.75,max(xs),1.5):
                for y in np.arange(min(ys)+.75,max(ys),1.5):
                    if inside((x,y),points):
                        result.append((float(x),float(y)))
        if len(result)>600:
            raise ValueError('한 임무의 관찰 범위가 너무 넓습니다. 구간을 나눠 주세요.')
        return result

    def free(self, x, y):
        c=self.catalog
        if self.solid_regions:
            point = Point(x, y)
            if any(region.covers(point) for region in self.solid_regions):
                return False
        u,v=c.world_to_pixel(Pose(x=x,y=y,yaw=0))
        u,v=int(round(u)),int(round(v))
        if not (0<=u<c.width and 0<=v<c.height):
            return False
        if self.clearance is None:
            with c.lock:
                cached=getattr(c,'_semantic_clearance',None)
                if cached is None:
                    # OpenCV is supplied by this ROS image; the SciPy fallback
                    # keeps the web package portable. Cache one float32 grid.
                    try:
                        import cv2
                        padded=np.pad((c.occupancy==0).astype(np.uint8),1)
                        cached=cv2.distanceTransform(padded,cv2.DIST_L2,cv2.DIST_MASK_PRECISE)[1:-1,1:-1]*c.resolution
                    except ImportError:
                        from scipy.ndimage import distance_transform_edt
                        cached=distance_transform_edt(np.pad(c.occupancy==0,1))[1:-1,1:-1].astype(np.float32)*c.resolution
                    c._semantic_clearance=cached
                self.clearance=cached
        # Padded footprint circumscribed radius .696m + grid/rounding allowance.
        return self.clearance[v,u] >= .76

    def visible(self, origin, target, terminal_tolerance=0.):
        return map_line_visible(self.catalog, origin, target, terminal_tolerance)

    def plan(self, target_id, start=None, question='', view_adjustment='', *, offer_views=False):
        from .observation_task import compile_task
        f=next((f for f in self.store.features() if f.id==target_id),None)
        if not f:
            raise ValueError('관찰 대상이 없습니다.')
        task=compile_task(self,f,question,view_adjustment)
        return self._plan_task(f,task,start,offer_views=offer_views)

    def plan_point(self, point, start=None, question='', view_adjustment=''):
        # User intent is not surveyed semantics. Never save this temporary point
        # as a verified feature or grant it occupied-endpoint tolerance.
        from .observation_task import ObservationTask
        p=Pose(x=point['x'],y=point['y'],yaw=0)
        u,v=self.catalog.world_to_pixel(p)
        u,v=int(round(u)),int(round(v))
        if not (0<=u<self.catalog.width and 0<=v<self.catalog.height):
            raise ValueError('지도 안에서 살펴볼 지점을 다시 표시해 주세요.')
        if self.catalog.occupancy[v,u]!=0:
            raise ValueError('찍어 주신 곳은 장애물이나 아직 확인하지 못한 공간이에요. 대상 바로 앞의 확인된 공간에 다시 표시해 주세요.')
        if view_adjustment and not re.search(r'중앙|가운데|정면|똑바로|가까이|가깝게|멀리|떨어져|자세히',view_adjustment):
            raise ValueError('대상을 가운데에 둘지, 더 가까이 또는 멀리에서 볼지 알려주세요.')
        close=bool(re.search(r'가까이|가깝게|자세히|읽|문구',view_adjustment+' '+question))
        f=SimpleNamespace(id='map_target',name='지도에서 지정한 대상',revision=0,kind='landmark',
            geometry=Geometry(type='Point',points=[(p.x,p.y)]),uncertainty_m=.5,evidence=[])
        task=ObservationTask([f],[(p.x,p.y)],[0.],'user_point','inspect',4. if close else 8.,1,question,
            True,5. if re.search(r'멀리|떨어져',view_adjustment) else 1.5,'user_selected_point_only')
        result=self._plan_task(f,task,start)
        result.update(source='user_map_target',user_target={'x':p.x,'y':p.y})
        result['observation_task']['references']=[]
        result['limitations'].append('사용자가 안내지도에서 지정한 지점이며 시설의 실측 위치나 전체 구역을 뜻하지 않습니다.')
        return result

    def plan_region(self, geometry, start=None, question='', view_adjustment='', photo_quantity=None, source_text=''):
        from .dialogue_grounding import observation_objective
        from .map_target import MapTargetInput, region_subject
        from .observation_task import ObservationTask
        selection=MapTargetInput(**geometry,map_fingerprint=self.catalog.fingerprint,context_id='planner')
        points=selection.points
        for x,y in points:
            u,v=self.catalog.world_to_pixel(Pose(x=x,y=y,yaw=0))
            if not (0<=u<self.catalog.width and 0<=v<self.catalog.height):
                raise ValueError('지도 안에서 살펴볼 구간을 다시 그려 주세요.')
        polygon=Polygon(points);x1,y1,x2,y2=polygon.bounds
        samples=[];excluded=0
        # Bound both resolution and work. Samples describe known ground only;
        # skipped unknown/occupied ground is never claimed as observed.
        spacing=1. if polygon.area<30 else max(2.,math.sqrt(polygon.area/200.))
        for x in np.arange(x1+spacing/2,x2,spacing):
            for y in np.arange(y1+spacing/2,y2,spacing):
                if not polygon.covers(Point(x,y)):continue
                u,v=self.catalog.world_to_pixel(Pose(x=x,y=y,yaw=0))
                u,v=int(round(u)),int(round(v))
                if 0<=u<self.catalog.width and 0<=v<self.catalog.height and self.catalog.occupancy[v,u]==0:
                    samples.append((float(x),float(y)))
                else:excluded+=1
        if not samples:raise ValueError('그린 구간에 확인된 지면이 없어요. 지도에 확인된 길 쪽으로 다시 그려 주세요.')
        if len(samples)>300:raise ValueError('탐색 구간을 조금 작게 나눠 그려 주세요.')
        if view_adjustment and not re.search(r'중앙|가운데|정면|똑바로|가까이|가깝게|멀리|떨어져|자세히',view_adjustment):
            raise ValueError('대상을 가운데에 둘지, 더 가까이 또는 멀리에서 볼지 알려주세요.')
        f=SimpleNamespace(id='map_target',name='지도에서 지정한 탐색 구간',revision=0,kind='landmark',
            geometry=Geometry(type='Polygon',points=[*points,points[0]] if points[-1]!=points[0] else points),uncertainty_m=.5,evidence=[])
        subject_request = source_text or question
        close=bool(re.search(r'가까이|가깝게|자세히|읽|문구',view_adjustment+' '+subject_request))
        subjects, focus = region_subject(self.catalog,polygon,samples,subject_request)
        minimum_views = 2 if polygon.area>=8 else 1
        max_views = 16
        if photo_quantity and photo_quantity.get('scope')=='total':
            max_views = photo_quantity['count']
            minimum_views = min(minimum_views,max_views)
        task=ObservationTask([f],subjects,[0.]*len(subjects),'user_region',observation_objective(question),
            4. if close else 8.,minimum_views,question,False,
            5. if re.search(r'멀리|떨어져',view_adjustment+' '+subject_request) else 1.5,'user_selected_region_known_ground')
        result=self._plan_task(f,task,start,allow_partial=True,candidate_positions=samples,
                               min_stop_separation=2.,max_views=max_views)
        result.update(source='user_map_region',user_region=selection.geometry(),excluded_sample_count=excluded)
        result['observation_task']['references']=[]
        result['observation_task']['region_subject']=focus
        if focus['scope']=='focus':
            result['limitations'].append(f"{focus['name']} 쪽의 확인된 지면을 우선 관찰합니다.")
        result['limitations'].append('안내지도에 그린 범위 중 확인된 지면만 검사하며 장애물·미확인 공간의 관측을 보장하지 않습니다. 연결 경로는 범위를 벗어날 수 있습니다.')
        return result

    def plan_destination(self, point, start=None, question='', view_adjustment='', reference=None, task_type='inspect'):
        from .observation_task import ObservationTask,shape
        p=Pose(x=point['x'],y=point['y'],yaw=0)
        if not self.free(p.x,p.y):
            raise ValueError('선택한 도착점에는 로버가 안전하게 설 공간이 부족해요. 길 안쪽의 다른 지점을 찍어 주세요.')
        if task_type=='navigate':
            # Preserve the chosen XY exactly. Navigation needs no camera model.
            yaw=math.atan2(p.y-start['y'],p.x-start['x']) if start and math.dist((p.x,p.y),(start['x'],start['y']))>.1 else (start or {}).get('yaw',0.)
            return {'target_id':'map_target','target_name':'선택한 도착점','map_fingerprint':self.catalog.fingerprint,
                'frame_id':'map','stops':[{'pose':{'x':p.x,'y':p.y,'yaw':yaw},'sample_ids':[]}],
                'source':'user_destination','user_destination':{'x':p.x,'y':p.y},
                'observation_task':{'objective':'approach_only','coverage_scope':'destination_only'}}
        if view_adjustment and re.search(r'가까이|가깝게|멀리|떨어져',view_adjustment):
            raise ValueError('직접 찍은 도착점은 그대로 유지해요. 거리를 바꾸려면 지도에서 새 도착점을 찍어 주세요.')
        features=[];samples=[];tolerances=[]
        if reference:
            ids={r['id'] for r in reference.get('references',[])}
            features=[f for f in self.store.features() if f.id in ids and f.status=='verified' and f.geometry]
            samples=[tuple(v) for v in reference.get('samples',[])]
            tolerances=[max((f.uncertainty_m or 0 for f in features if shape(f).distance(Point(s))<.05),default=0.) for s in samples]
        if not samples:
            # Without a grounded viewing target, choose an open view of nearby
            # known ground. Never interpret the destination itself as the target.
            for radius in (3.,5.):
                for angle in np.arange(0,2*math.pi,math.pi/8):
                    x,y=p.x+radius*math.cos(angle),p.y+radius*math.sin(angle)
                    u,v=self.catalog.world_to_pixel(Pose(x=x,y=y,yaw=0));u,v=int(round(u)),int(round(v))
                    if 0<=u<self.catalog.width and 0<=v<self.catalog.height and self.catalog.occupancy[v,u]==0:
                        samples.append((x,y));tolerances.append(0.)
        if not samples:raise ValueError('선택한 도착점에서 확인할 수 있는 주변 지면이 없어요. 다른 지점을 찍어 주세요.')
        f=SimpleNamespace(id='map_target',name='선택한 도착점',revision=0,kind='landmark',
            geometry=Geometry(type='Point',points=[(p.x,p.y)]),uncertainty_m=.5,evidence=[])
        task=ObservationTask(features or [f],samples,tolerances,'fixed_destination','inspect',8.,1,question,
            False,1.5,'user_destination_view_only')
        try:result=self._plan_task(f,task,start,fixed_position=(p.x,p.y),allow_partial=True)
        except ValueError as error:
            if '포즈' in str(error):raise ValueError('선택한 도착점에서는 요청한 대상을 볼 방향을 찾지 못했어요. 다른 도착점을 찍거나 살펴볼 곳을 다시 알려주세요.') from error
            raise
        result.update(target_name='선택한 도착점',source='user_destination',user_destination={'x':p.x,'y':p.y},
            heading_source='previous_target' if reference else 'nearby_known_ground')
        result['observation_task']['references']=[{'id':f.id,'revision':f.revision} for f in features]
        result['limitations'].append('선택한 도착점에서 보이는 범위만 확인하며 위치는 자동으로 옮기지 않습니다.')
        return result

    def _plan_task(self, f, task, start, fixed_position=None, allow_partial=False, *,
                   candidate_positions=None, min_stop_separation=.05, max_views=16, offer_views=False):
        if not 1 <= task.min_views <= max_views <= 16:
            raise ValueError('요청한 촬영 수량으로 이 범위의 관찰 지점을 구성할 수 없어요.')
        with self.store.connect() as db:
            row=db.execute("SELECT value FROM metadata WHERE key='camera_model'").fetchone()
        if not row:
            raise ValueError('카메라 보정값이 없습니다. RGB-D 프레임 색인이 필요합니다.')
        camera=json.loads(row[0]);C=np.asarray(camera['camera_to_base'],float)
        if C.shape!=(3,4) or not np.isfinite(C).all() or not camera['fx']>0:
            raise ValueError('카메라 보정값이 올바르지 않습니다.')
        camera_yaw=math.atan2(C[1,2],C[0,2])
        hfov=min(math.atan(camera['cx']/camera['fx']),math.atan((camera['width']-camera['cx'])/camera['fx']))
        if hfov<.25:
            raise ValueError('관찰용 카메라 시야가 너무 좁습니다.')
        samples=task.samples
        uncertainty=max(x.uncertainty_m for x in task.features)
        # An entrance blockage must be inspected from the observed approach
        # side, not by first driving through the entrance to photograph it.
        # Only consistent, independently measured RGB-D views define a side.
        approach_sides=[];observed_sectors=[];surface_views=[]
        parking_views=[];parking_poses=[]
        for feature in task.features:
            if getattr(feature,'geometry_scope','object')=='observed_surface' and feature.geometry.type=='Point':
                center=feature.geometry.points[0];angles=[]
                with self.store.connect() as db:
                    for node in {e.node_id for e in feature.evidence if e.method=='rgbd_multiview' and e.node_id}:
                        row=db.execute('SELECT pose FROM frames WHERE node_id=?',(node,)).fetchone()
                        pose=json.loads(row[0]) if row and row[0] else None
                        if pose:
                            angles.append(math.atan2(pose['y']-center[1],pose['x']-center[0]))
                            surface_views.append((center,pose,node))
                if len(angles)<2:raise ValueError('이 대상을 살펴볼 접근 방향을 아직 확인하지 못했어요.')
                angle=math.atan2(sum(math.sin(a) for a in angles),sum(math.cos(a) for a in angles))
                if any(abs(math.atan2(math.sin(a-angle),math.cos(a-angle)))>math.pi/4 for a in angles):
                    raise ValueError('확인된 관찰 방향들이 달라서 어느 면을 살펴볼지 먼저 확인해야 해요.')
                observed_sectors.append((center,angle))
            if feature.kind=='parking_section':
                headings=[]
                with self.store.connect() as db:
                    for node in {e.node_id for e in feature.evidence if e.method=='rgbd_multiview' and e.node_id}:
                        row=db.execute('SELECT pose FROM frames WHERE node_id=?',(node,)).fetchone()
                        pose=json.loads(row[0]) if row and row[0] else None
                        if pose:
                            headings.append(pose['yaw']);parking_poses.append(pose)
                if len(headings)>=2:
                    heading=math.atan2(sum(math.sin(v) for v in headings),sum(math.cos(v) for v in headings))
                    if all(abs(math.atan2(math.sin(v-heading),math.cos(v-heading)))<.35 for v in headings):
                        parking_views.append((LineString(feature.geometry.points) if feature.geometry.type=='LineString' else Point(feature.geometry.points[0]),heading))
            if feature.kind!='entrance' or feature.geometry.type!='LineString':
                continue
            a,b=feature.geometry.points[0],feature.geometry.points[-1]
            length=math.dist(a,b)
            if length<.1:continue
            normal=(-(b[1]-a[1])/length,(b[0]-a[0])/length)
            nodes={e.node_id for e in feature.evidence if e.method=='rgbd_multiview' and e.node_id}
            offsets=[]
            with self.store.connect() as db:
                for node in nodes:
                    row=db.execute('SELECT pose FROM frames WHERE node_id=?',(node,)).fetchone()
                    pose=json.loads(row[0]) if row and row[0] else None
                    if pose:offsets.append((pose['x']-a[0])*normal[0]+(pose['y']-a[1])*normal[1])
            if len(offsets)>=2 and (min(offsets)>.5 or max(offsets)<-.5):
                approach_sides.append((LineString(feature.geometry.points),a,normal,1 if min(offsets)>.5 else -1))
        # Generate positions from metric targets, never from a display polygon.
        positions=set()
        for x,y in (samples if candidate_positions is None else ()):
            for r in ((2.,3.,3.8) if task.max_distance<=4 else (2.5,4.5,7)):
                for angle in np.arange(0,2*math.pi,math.pi/12 if parking_views else math.pi/4):
                    positions.add((round(x+r*math.cos(angle),2),round(y+r*math.sin(angle),2)))
        # Include frontal approaches to measured surfaces and nearby lateral
        # offsets. Per-sample rings alone miss the facade midpoint/road interior.
        surfaces=[]
        surfaces.extend((center,(math.cos(angle),math.sin(angle))) for center,angle in observed_sectors)
        for feature in task.features:
            if feature.geometry.type!='LineString' or feature.kind=='parking_section':continue
            points=feature.geometry.points;a,b=points[0],points[-1]
            length=math.dist(a,b)
            if length<.1:continue
            center=((a[0]+b[0])/2,(a[1]+b[1])/2)
            tangent=((b[0]-a[0])/length,(b[1]-a[1])/length)
            normal=(-tangent[1],tangent[0]);surfaces.append((center,normal))
            for radius in np.arange(2.,task.max_distance,.5):
                for side in (-1,1):
                    for lateral in (-2.,-1.,-.5,0.,.5,1.,2.):
                        positions.add((round(center[0]+side*radius*normal[0]+lateral*tangent[0],2),
                                       round(center[1]+side*radius*normal[1]+lateral*tangent[1],2)))
        region=Polygon(f.geometry.points) if task.relation=='user_region' else None
        # A ground/curb return can block a 2D ray even though RGB-D shows the
        # reviewed surface above it. Retain those measured camera locations as
        # additional candidates, never extrapolating to a new optical centre.
        positions.update((pose['x'],pose['y']) for _,pose,_ in surface_views)
        for center,pose,_ in surface_views:
            old_origin=(pose['x']+math.cos(pose['yaw'])*C[0,3]-math.sin(pose['yaw'])*C[1,3],
                        pose['y']+math.sin(pose['yaw'])*C[0,3]+math.cos(pose['yaw'])*C[1,3])
            aimed_yaw=math.atan2(center[1]-old_origin[1],center[0]-old_origin[0])-camera_yaw
            # Recentring an off-axis target moves an offset camera. Compensate
            # base XY so the optical centre stays at the measured viewpoint.
            # This is a candidate pose, not an instruction to turn in place;
            # footprint and Ackermann route checks still apply.
            positions.add((old_origin[0]-math.cos(aimed_yaw)*C[0,3]+math.sin(aimed_yaw)*C[1,3],
                           old_origin[1]-math.sin(aimed_yaw)*C[0,3]-math.cos(aimed_yaw)*C[1,3]))
        if region is not None:
            positions={(round(x,2),round(y,2)) for x,y in samples}
        if fixed_position is not None:positions={fixed_position}
        if len(positions)>24000:
            raise ValueError('관찰 후보가 너무 많습니다. 구역을 나눠 주세요.')
        # Try parallel straight aisle tracks derived from measured camera
        # travel, not the artwork. Only a fully visible, clear track wins.
        tracks=[];track_yaws={}
        if parking_views and parking_poses and fixed_position is None:
            heading=math.atan2(sum(math.sin(h) for _,h in parking_views),sum(math.cos(h) for _,h in parking_views))
            if all(abs(math.atan2(math.sin(h-heading),math.cos(h-heading)))<.35 for _,h in parking_views):
                axis=(math.cos(heading),math.sin(heading));normal=(-axis[1],axis[0])
                center=float(np.median([p['x']*normal[0]+p['y']*normal[1] for p in parking_poses]))
                along=[x*axis[0]+y*axis[1] for x,y in samples]
                for sign in ((1,-1) if start else (1,)):
                    yaw=math.atan2(sign*axis[1],sign*axis[0])
                    projected=[sign*t for t in along]
                    for lateral in np.arange(-2.,2.01,.5):
                        track=set()
                        for t in np.arange(min(projected)-7.,max(projected)-1.,1.):
                            p=(float(sign*t*axis[0]+(center+lateral)*normal[0]),
                               float(sign*t*axis[1]+(center+lateral)*normal[1]))
                            track.add(p)
                            track_yaws.setdefault(p,set()).add(yaw)
                        tracks.append((yaw,track))
                        positions.update(track)
        if candidate_positions is not None:
            permitted = set(candidate_positions)
            positions = permitted if fixed_position is None else permitted.intersection({fixed_position})
            tracks = [(yaw,track & positions) for yaw,track in tracks]
            track_yaws = {xy:yaws for xy,yaws in track_yaws.items() if xy in positions}
        # Membership of a target sample in a measured row or entrance is
        # fixed. The allowed viewing angle and side still depend on the pose.
        row_headings = [[heading for geometry, heading in parking_views
                         if geometry.distance(Point(sample)) < .01] for sample in samples]
        entrance_sides = [[(a, normal, side) for line, a, normal, side in approach_sides
                           if line.distance(Point(sample)) < .01] for sample in samples]
        candidates=[];visibility_evidence={}
        for x,y in sorted(positions):
            if not self.free(x,y):
                continue
            near=[i for i,t in enumerate(samples) if 1.5<=math.dist((x,y),t)<=task.max_distance+.4]
            # Derive base yaw from calibrated optical axis and camera offset.
            bearings=sorted(near,key=lambda i:math.atan2(samples[i][1]-y,samples[i][0]-x))
            directions=bearings[::max(1,math.ceil(len(bearings)/8))]
            aims=[samples[i] for i in directions]
            if near:aims.insert(0,tuple(np.mean([samples[i] for i in near],axis=0)))
            headings=sorted(track_yaws.get((x,y),()))
            trial_yaws=list(headings)
            if not headings:
                for target in aims:
                    yaw=math.atan2(target[1]-y,target[0]-x)-camera_yaw
                    for _ in range(2):
                        origin=(x+math.cos(yaw)*C[0,3]-math.sin(yaw)*C[1,3],
                                y+math.sin(yaw)*C[0,3]+math.cos(yaw)*C[1,3])
                        yaw=math.atan2(target[1]-origin[1],target[0]-origin[0])-camera_yaw
                    trial_yaws.append(yaw)
            for yaw in trial_yaws:
                origin=(x+math.cos(yaw)*C[0,3]-math.sin(yaw)*C[1,3],
                        y+math.sin(yaw)*C[0,3]+math.cos(yaw)*C[1,3])
                covered=set();visual_nodes=set()
                for j in near:
                    if any(math.dist(center,samples[j])<.05 and
                           abs(math.atan2(math.sin(math.atan2(origin[1]-center[1],origin[0]-center[0])-angle),
                                          math.cos(math.atan2(origin[1]-center[1],origin[0]-center[0])-angle)))>math.pi/4
                           for center,angle in observed_sectors):continue
                    if not headings and any(abs(math.atan2(math.sin(yaw-heading),math.cos(yaw-heading)))>math.radians(35)
                           for heading in row_headings[j]):continue
                    if any(((origin[0]-a[0])*normal[0]+(origin[1]-a[1])*normal[1])*side<.5
                           for a,normal,side in entrance_sides[j]):
                        continue
                    bearing=math.atan2(samples[j][1]-origin[1],samples[j][0]-origin[0])
                    distance=math.dist(origin,samples[j])
                    margin=.12+math.atan2(uncertainty+.25,max(1.5,distance))
                    delta=abs(math.atan2(math.sin(bearing-yaw-camera_yaw),math.cos(bearing-yaw-camera_yaw)))
                    if task.min_distance<=distance<=task.max_distance and delta<=hfov-margin:
                        visible=self.visible(origin,samples[j],task.tolerances[j])
                        if not visible:
                            for center,pose,node in surface_views:
                                old_origin=(pose['x']+math.cos(pose['yaw'])*C[0,3]-math.sin(pose['yaw'])*C[1,3],
                                            pose['y']+math.sin(pose['yaw'])*C[0,3]+math.cos(pose['yaw'])*C[1,3])
                                same_optical_center=math.dist(origin,old_origin)<=.001
                                same_recorded_base=(math.dist((x,y),(pose['x'],pose['y']))<.001 and math.dist(origin,old_origin)<=.06)
                                if math.dist(center,samples[j])<.001 and (same_optical_center or same_recorded_base):
                                    visible=True;visual_nodes.add(node)
                        if visible:covered.add(j)
                if covered:
                    candidate=(x,y,math.atan2(math.sin(yaw),math.cos(yaw)),covered)
                    candidates.append(candidate);visibility_evidence[id(candidate)]=sorted(visual_nodes)
        def quality(candidate):
            x,y,yaw,covered=candidate
            origin=(x+math.cos(yaw)*C[0,3]-math.sin(yaw)*C[1,3],
                    y+math.sin(yaw)*C[0,3]+math.cos(yaw)*C[1,3])
            deltas=[math.atan2(math.sin(math.atan2(samples[j][1]-origin[1],samples[j][0]-origin[0])-yaw-camera_yaw),
                               math.cos(math.atan2(samples[j][1]-origin[1],samples[j][0]-origin[0])-yaw-camera_yaw)) for j in covered]
            centering=abs((max(deltas)+min(deltas))/2)
            u,v=self.catalog.world_to_pixel(Pose(x=x,y=y,yaw=yaw))
            clearance=float(self.clearance[int(round(v)),int(round(u))])
            front=max((abs((origin[0]-center[0])*normal[0]+(origin[1]-center[1])*normal[1])/max(.01,math.dist(origin,center))
                       for center,normal in surfaces),default=1.)
            score=1.8*min(clearance/2.5,1.)+1.2*(1-min(centering/hfov,1.))+.9*front
            return score,{'clearance_m':clearance,'image_center_error_deg':math.degrees(centering),
                          'surface_view_angle_deg':math.degrees(math.acos(min(1.,front))) if surfaces else None,
                          'historical_visibility_nodes':visibility_evidence[id(candidate)]}
        qualities={id(c):quality(c) for c in candidates}
        if task.frontal:
            candidates=[c for c in candidates if qualities[id(c)][1]['image_center_error_deg']<=5 and
                        (qualities[id(c)][1]['surface_view_angle_deg'] is None or qualities[id(c)][1]['surface_view_angle_deg']<=10)]
        straight_track=False
        viable=[]
        for direction,track in tracks:
            options=[c for c in candidates if c[:2] in track and math.cos(direction-c[2])>.999]
            if not options or set().union(*(c[3] for c in options))!=set(range(len(samples))):continue
            ordered=sorted(options,key=lambda c:c[0]*math.cos(c[2])+c[1]*math.sin(c[2]))
            a,b=ordered[0][:2],ordered[-1][:2]
            if any(not self.free(a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t) for t in np.linspace(0,1,max(2,math.ceil(math.dist(a,b)/.25)))):continue
            remaining=set(range(len(samples)));chosen=[];pool=options[:]
            while remaining and pool and len(chosen)<max_views:
                best=max(pool,key=lambda c:(len(c[3]&remaining),qualities[id(c)][0]))
                if not best[3]&remaining:break
                chosen.append(best);remaining-=best[3]
                pool=[c for c in pool if math.dist(c[:2],best[:2])>=max(1.,min_stop_separation)]
            if not remaining and len(chosen)>=task.min_views:
                # Select the approach side only among complete, visible and clear passes.
                # Compare both ends on the same line before ranking camera quality.
                nearer_entry = not start or math.dist((start['x'],start['y']),a)<=math.dist((start['x'],start['y']),b)
                viable.append(((nearer_entry,sum(qualities[id(c)][0] for c in chosen)/len(chosen)),chosen))
        if viable:
            candidates=max(viable,key=lambda item:item[0])[1];straight_track=True
        elif tracks:
            candidates=[c for c in candidates if c[:2] not in track_yaws]
        complete_views = [c for c in candidates if len(c[3])==len(samples)] if offer_views and task.min_views==1 else []
        uncovered=set(range(len(samples))); selected=[]
        current=(start['x'],start['y']) if start else tuple(samples[0])
        while uncovered and len(selected)<max_views:
            scored=[((len(c[3]&uncovered),qualities[id(c)][0]-.005*math.dist(current,c[:2])),i,c) for i,c in enumerate(candidates) if c[3]&uncovered]
            if not scored:
                break
            _,i,c=max(scored,key=lambda a:(a[0],-a[1]))
            selected.append(c);uncovered-=c[3];current=c[:2]
            # Remove coincident destinations, not every nearby useful view.
            # A short separation does not imply an in-place turn: the native
            # Ackermann planner must construct and validate the connecting path.
            candidates=[other for other in candidates if math.dist(c[:2],other[:2])>=min_stop_separation]
        if (uncovered and not allow_partial) or not selected:
            raise ValueError(f'대상 {len(samples)}개 표본 중 {len(uncovered)}개를 볼 수 있는 안전한 포즈가 없습니다. 추가 매핑이나 구간 분할이 필요합니다.')
        while len(selected)<task.min_views:
            alternatives=[c for c in candidates if c[3] and
                          all(math.dist(c[:2],prior[:2])>=max(2.,min_stop_separation) for prior in selected)]
            if not alternatives:
                raise ValueError('이 범위는 서로 떨어진 두 곳 이상의 관측이 필요합니다.')
            best = max(alternatives,key=lambda c:(len(c[3] & uncovered),len(c[3]),qualities[id(c)][0]))
            selected.append(best)
            uncovered -= best[3]
        stops=[{'pose':{'x':c[0],'y':c[1],'yaw':c[2]},'sample_ids':sorted(c[3]),'view_quality':qualities[id(c)][1]} for c in selected]
        if straight_track:
            yaw=stops[0]['pose']['yaw']
            stops.sort(key=lambda s:s['pose']['x']*math.cos(yaw)+s['pose']['y']*math.sin(yaw))
        elif parking_views and len(stops)>1:
            # Follow the observed aisle direction instead of alternating ends
            # according to the greedy set-cover selection order.
            heading=math.atan2(sum(math.sin(h) for _,h in parking_views),sum(math.cos(h) for _,h in parking_views))
            if all(abs(math.atan2(math.sin(h-heading),math.cos(h-heading)))<.6 for _,h in parking_views):
                stops.sort(key=lambda s:s['pose']['x']*math.cos(heading)+s['pose']['y']*math.sin(heading))
        name=(' · '.join(x.name for x in task.features)+' 사이 구간' if task.relation=='between' else
              f.name+' 주변' if task.relation=='surroundings' else
              task.features[0].name+(f' 외 {len(task.features)-1}개 시설' if len(task.features)>1 else ''))
        if task.coverage_scope=='verified_sections_only':name=f.name+' · 확인된 주차열 구간'
        choices = []
        if len(stops)==1 and complete_views:
            choices = [stops[0]]
            for candidate in sorted(complete_views,key=lambda c:qualities[id(c)][0],reverse=True):
                x,y,yaw,ids = candidate
                if any(math.hypot(x-s['pose']['x'],y-s['pose']['y']) < .8 for s in choices):
                    continue
                choices.append({'pose':{'x':x,'y':y,'yaw':yaw},'sample_ids':sorted(ids),'view_quality':qualities[id(candidate)][1]})
                if len(choices)==4:
                    break
        return {**({'view_options':choices} if choices else {}),'target_id':f.id,'target_name':name[:80],'feature_revision':f.revision,
                'map_fingerprint':self.catalog.fingerprint,'frame_id':'map','stops':stops,
                'travel_style':'straight_aisle' if straight_track else 'viewpoints','samples':samples,'unobserved_sample_ids':sorted(uncovered),'sample_coverage':1-len(uncovered)/len(samples),'route_validated':False,
                'observation_task':task.describe(),
                'limitations':['정적 2D 시야 표본 검사이며 실제 가림·주차면 식별은 도착 후 영상으로 확인합니다.',
                                '저장된 카메라 보정값 기준. 수직 시야·실차 촬영 범위 검증 필요. 각 이동은 Nav2 경로 검사를 거칩니다.']}
