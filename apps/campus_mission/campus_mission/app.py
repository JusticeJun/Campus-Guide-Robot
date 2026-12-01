import json
import math
import argparse
import asyncio
import base64
from contextlib import asynccontextmanager
import fcntl
import hmac
import os
from pathlib import Path
import re
import shutil
import time

from fastapi import FastAPI, Header, HTTPException, Depends, Query
from fastapi.encoders import jsonable_encoder
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field

from .ai import AI
from .map_target import MapTargetInput
from .bridge import RosBridge, PreviewBridge
from .catalog import Catalog, Place, Pose
from .semantic import Feature, ObservationPlanner
from .semantic_ingest import frame_image
from .manager import Manager
from .runtime import Runtime
from .conversation import Conversation
from .edge_resources import EdgeResources
from .offline_lock import offline_gpu_busy, ensure_no_discovery
from .tunnel_status import active_tunnel_url

ROOT = Path(__file__).resolve().parents[1]


def snapshot_response(data):
    # Recorded routes and telemetry are already plain JSON. Keep FastAPI's
    # conversions and reserved SQLAlchemy key filtering for other payloads.
    try:
        response = JSONResponse(data)
    except (TypeError, ValueError):
        pass
    else:
        if b'"_sa' not in response.body:
            return response
    return JSONResponse(jsonable_encoder(data))


class MissionRequest(BaseModel):
    conversation_id: str = Field(default='buttons',min_length=1,max_length=100,pattern='^[a-zA-Z0-9_-]+$')
    model_config = ConfigDict(extra='forbid')
    request_key: str = Field(min_length=8, max_length=100)
    place_id: str = Field(default='', max_length=64)
    task: str = Field(pattern='^(navigate|photograph|inspect)$')
    question: str = Field(default='', max_length=2000)
    nearest: bool = False
    category: str = Field(default='', max_length=40)


class ChatRequest(BaseModel):
    reanalyze_mission_id: str = Field(default='',max_length=64)
    map_target: MapTargetInput | None = None
    clarification_id: str = Field(default='',max_length=64)
    choice_id: str = Field(default='',max_length=64)
    start: None = None  # Old clients may send null; operator coordinates are rejected.
    model_config = ConfigDict(extra='forbid')
    text: str = Field(min_length=1, max_length=2000)
    request_key: str = Field(min_length=8, max_length=100)
    conversation_id: str = Field(default='default', min_length=1, max_length=100, pattern='^[a-zA-Z0-9_-]+$')


class PlanExecution(BaseModel):
    model_config = ConfigDict(extra='forbid')
    conversation_id: str = Field(min_length=1,max_length=100,pattern='^[a-zA-Z0-9_-]+$')
    request_key: str = Field(min_length=8,max_length=100)


class SessionExpiration(BaseModel):
    model_config = ConfigDict(extra='forbid')
    conversation_id: str = Field(min_length=1,max_length=100,pattern='^[a-zA-Z0-9_-]+$')


class ChatCancellation(PlanExecution):
    operation_id: str = Field(min_length=1, max_length=100)
    plan_operation: str | None = Field(default=None, pattern='^(route|execute)$')


class ReviewedPlan(PlanExecution):
    review_id: str = Field(min_length=1, max_length=100)


class MissionControl(BaseModel):
    model_config = ConfigDict(extra='forbid')
    mission_id: str = Field(min_length=1, max_length=100)


class PreparationControl(BaseModel):
    model_config = ConfigDict(extra='forbid')
    request_id: str = Field(min_length=1, max_length=100)


class SemanticPlanRequest(BaseModel):
    model_config = ConfigDict(extra='forbid')
    text: str = Field(default='', max_length=2000)
    target_id: str = Field(default='', max_length=64)


def create_app(config, bridge=None, ai=None):
    token = config.get('token','')
    if config['mode'] == 'live' and not token:
        raise ValueError('live 모드는 제어 링크 키(CAMPUS_WEB_TOKEN)가 필요합니다.')
    catalog = Catalog(config['map_yaml'],config['places_file'])
    if not catalog.path.exists():
        seed = ROOT/'config/map1.places.yaml'
        if seed.exists():
            try:
                example = Catalog(config['map_yaml'],seed)
                for p in example.places.values():
                    catalog.save(p)
            except ValueError:
                pass  # New maps always start empty, never inherit map1 coordinates.

    @asynccontextmanager
    async def lifespan(app):
        # Refuse a second web owner even if another HTTP port was selected.
        lock_path = Path(config['data_dir'])/'mission.lock'
        lock_path.parent.mkdir(parents=True, exist_ok=True)
        with lock_path.open('w') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            app.state.bridge = bridge or (RosBridge(config) if config['mode']=='live' else PreviewBridge())
            app.state.ai = ai or AI()
            app.state.manager = Manager(catalog,app.state.bridge,app.state.ai,config['data_dir'])
            app.state.manager.require_approval = True
            app.state.manager.require_armed = bool(config.get('service_controls'))
            app.state.runtime = Runtime(app.state.bridge, app.state.manager) if config.get('service_controls') else None
            app.state.edge = None
            if getattr(app.state.ai, 'provider', None) == 'ollama' and config['mode'] == 'live':
                app.state.edge = EdgeResources(app.state.bridge, app.state.runtime, catalog)
                app.state.ai.resources = app.state.edge
            app.state.conversation = Conversation(app.state.manager, app.state.runtime, app.state.ai)
            app.state.manager.preparation_in_progress = lambda: bool(app.state.runtime and
                app.state.runtime.state.get('phase') in ('starting', 'localizing', 'recovering', 'arming', 'canceling', 'cancel_failed')) or bool(app.state.edge and (app.state.edge.inference_active or app.state.edge.memory_blocked))
            if app.state.edge and app.state.runtime:
                app.state.edge.start_preload(app.state.ai,
                    lambda: not app.state.manager.active and not app.state.conversation.busy)
            try:
                yield
            finally:
                try:
                    await app.state.conversation.close()
                finally:
                    try:
                        if app.state.edge and app.state.runtime:
                            await app.state.edge.release()
                    finally:
                        try:
                            if app.state.runtime:
                                await app.state.runtime.close()
                        finally:
                            await app.state.manager.close()

    app = FastAPI(title='PKNU Campus Rover', lifespan=lifespan, docs_url=None, redoc_url=None)

    async def access(authorization: str = Header(default='')):
        if token and not hmac.compare_digest(authorization, 'Bearer '+token):
            raise HTTPException(401,'전달받은 제어 링크로 접속해 주세요.')

    @app.middleware('http')
    async def privacy_headers(request, call_next):
        response = await call_next(request)
        response.headers['Referrer-Policy'] = 'no-referrer'
        response.headers['X-Robots-Tag'] = 'noindex, nofollow'
        if request.url.path.startswith('/api/'):
            response.headers.setdefault('Cache-Control', 'no-store')
        elif request.url.path in ('/', '/index.html', '/app.js', '/style.css', '/midnight.css'):
            response.headers['Cache-Control'] = 'no-cache'
        return response

    from fastapi.exceptions import RequestValidationError
    @app.exception_handler(RequestValidationError)
    async def invalid_input(_, exc):
        from fastapi.responses import JSONResponse
        errors=exc.errors()
        details=[str(e.get('ctx',{}).get('error')) for e in errors
                 if 'map_target' in e.get('loc',()) and e.get('ctx',{}).get('error')]
        message=details[0] if details else ('지도에 지점이나 영역을 다시 표시해 주세요.' if any('map_target' in e.get('loc',()) for e in errors) else '입력 내용을 확인하고 다시 보내 주세요.')
        return JSONResponse(status_code=422,content={'detail':message})

    @app.exception_handler(ValueError)
    async def invalid(_, exc):
        from fastapi.responses import JSONResponse
        return JSONResponse(status_code=400,content={'detail':str(exc)})

    @app.exception_handler(RuntimeError)
    async def runtime(_, exc):
        from fastapi.responses import JSONResponse
        return JSONResponse(status_code=409,content={'detail':str(exc)})

    @app.exception_handler(asyncio.TimeoutError)
    async def response_timeout(_, exc):
        from fastapi.responses import JSONResponse
        return JSONResponse(status_code=409, content={'detail':'차량 응답이 지연되고 있습니다. 현재 진행 상태를 확인해 주세요.'})

    @app.get('/api/state',dependencies=[Depends(access)])
    async def state(include_history: bool = True, known_display: str = ''):
        from .location_readiness import display_state
        m = app.state.manager
        public_url = active_tunnel_url(config.get('port', 8080))
        rover = display_state(app.state.bridge.state)
        startup = None
        if app.state.runtime:
            from .runtime import startup_checks
            startup = {**app.state.runtime.snapshot(), 'request_id':getattr(app.state.runtime,'request_id',None),
                       'checks':startup_checks(rover)}
            if not rover['telemetry_fresh'] and startup['phase'] in ('ready','localized','arming'):
                startup['message'] = '현재 차량 상태를 다시 수신하고 있습니다.'
        map_info = catalog.describe()
        display = map_info['display']
        # The display revision includes every region and label. All changing
        # vehicle, plan and place fields still travel with every snapshot.
        if known_display and known_display == catalog.fingerprint + '.' + display['revision']:
            map_info['display'] = {k:v for k,v in display.items() if k not in ('regions','labels')}
            map_info['display']['geometry_cached'] = True
        return snapshot_response({'mode':config['mode'],'public_url':public_url,'ai_enabled':app.state.ai.enabled,
                'ai_provider':getattr(app.state.ai, 'provider', 'cloud'), 'offline_gpu_busy':offline_gpu_busy(),
                'chat':{**{k:v for k,v in app.state.conversation.state.items() if k!='draft_reply'},
                        'busy':app.state.conversation.busy},
                'edge':app.state.edge.snapshot() if app.state.edge else None,
                'model':app.state.ai.llm,'map':map_info,
                'rover':rover,'active':m.active, 'startup':startup,
                **({'history':m.history()} if include_history else {})})

    @app.post('/api/vehicle/prepare',dependencies=[Depends(access)])
    async def prepare_vehicle():
        async with app.state.conversation.lock:
            ensure_no_discovery()
            if not app.state.runtime:
                raise ValueError('서비스 모드에서 사용할 수 있습니다.')
            if app.state.edge:
                await app.state.edge.cancel_preload()
            if app.state.conversation.busy or (app.state.edge and app.state.edge.inference_active):
                raise ValueError('대화 요청 또는 로컬 모델 정리가 진행 중입니다. 완료하거나 취소하세요.')
            if app.state.edge:
                await app.state.edge.release()
            return await app.state.runtime.prepare()

    @app.post('/api/vehicle/recover',dependencies=[Depends(access)])
    async def recover_vehicle():
        async with app.state.conversation.lock:
            ensure_no_discovery()
            if not app.state.runtime:
                raise ValueError('서비스 모드에서 사용할 수 있습니다.')
            if app.state.edge:
                await app.state.edge.cancel_preload()
            if app.state.conversation.busy or (app.state.edge and app.state.edge.inference_active):
                raise ValueError('진행 중인 대화 요청을 먼저 취소하세요.')
            if app.state.edge:
                await app.state.edge.release()
            return await app.state.runtime.prepare(recover=True)

    @app.post('/api/vehicle/cancel-prepare',dependencies=[Depends(access)])
    async def cancel_prepare(request: PreparationControl):
        async with app.state.conversation.lock:
            runtime = app.state.runtime
            if not runtime:
                raise ValueError('서비스 모드에서 사용할 수 있습니다.')
            if request.request_id != runtime.request_id or runtime.state.get('phase') not in (
                    'starting','localizing','recovering','arming','canceling','cancel_failed'):
                raise RuntimeError('표시된 준비 요청이 종료되었거나 변경됐습니다. 현재 상태를 확인해 주세요.')
            return await runtime.cancel()

    @app.post('/api/vehicle/disarm',dependencies=[Depends(access)])
    async def disarm_vehicle():
        if not app.state.runtime:
            raise ValueError('서비스 모드에서 사용할 수 있습니다.')
        await app.state.conversation.cancel()
        if app.state.edge:
            await app.state.edge.cancel_preload()
        return await app.state.runtime.disarm()

    @app.get('/api/drive-map',dependencies=[Depends(access)])
    async def drive_map():
        from .location_readiness import display_state
        rover = display_state(app.state.bridge.state)
        active = app.state.manager.active or {}
        owned = active.get('nav_goal_id') and active['nav_goal_id'] == rover.get('path_goal_id')
        return snapshot_response({
            'map': {'fingerprint':catalog.fingerprint, 'origin':catalog.origin,
                    'resolution':catalog.resolution, 'rotation_deg':catalog.display.get('rotation_deg', 0)},
            'pose':rover.get('pose'), 'scan':rover.get('front_scan') if rover.get('pose_valid') else None,
            'request_key':active.get('request_key'), 'path':rover.get('path', []) if owned else [],
            'goal':active.get('goal'), 'session':rover.get('localization_session_id')})

    @app.get('/api/map.png',dependencies=[Depends(access)])
    async def map_image():
        return Response(catalog.png, media_type='image/png',headers={'Cache-Control':'private, max-age=3600'})

    @app.get('/api/map-display.png',dependencies=[Depends(access)])
    async def map_display_image():
        return Response(catalog.display_png, media_type='image/png',
                        headers={'Cache-Control':'private, max-age=3600'})

    @app.get('/api/semantic',dependencies=[Depends(access)])
    def semantic_map():
        return catalog.semantic.describe()

    @app.get('/api/semantic/discoveries',dependencies=[Depends(access)])
    def semantic_discoveries(kind: str = '', offset: int = 0):
        from .semantic_discovery import report
        return report(catalog.semantic,kind,offset)

    @app.put('/api/semantic/features',dependencies=[Depends(access)])
    def semantic_save(feature: Feature):
        if app.state.manager.active or app.state.conversation.busy:
            raise ValueError('임무 중에는 의미지도를 변경할 수 없습니다.')
        return catalog.semantic.save(feature).model_dump()

    @app.post('/api/semantic/plan',dependencies=[Depends(access)])
    def semantic_plan(request: SemanticPlanRequest):
        resolved = (catalog.semantic.resolve(request.text) if request.text else
                    {'status':'resolved','target_id':request.target_id})
        if resolved['status']!='resolved':
            return resolved
        try:
            plan=ObservationPlanner(catalog).plan(resolved['target_id'],app.state.bridge.state.get('pose'),request.text)
            return {'status':'planned','plan':plan}
        except ValueError as error:
            return {**resolved,'status':'blocked','message':str(error)}

    @app.get('/api/semantic/frames',dependencies=[Depends(access)])
    def semantic_frames(target_id: str = '', offset: int = 0, labeled: bool = True):
        if offset<0 or offset>100000:
            raise ValueError('프레임 페이지가 올바르지 않습니다.')
        with catalog.semantic.connect() as db:
            rows=db.execute('SELECT node_id,pose,label_state FROM frames ORDER BY node_id').fetchall()
            labels={n:json.loads(b) for n,b in db.execute("SELECT node_id,body FROM frame_labels ORDER BY CASE WHEN producer LIKE 'visual_review%' THEN 1 ELSE 0 END,created")}
        feature=next((f for f in catalog.semantic.features() if f.id==target_id),None)
        evidence={e.node_id for e in feature.evidence} if feature else set()
        center=None
        if feature and feature.geometry:
            points=feature.geometry.points
            center=(sum(p[0] for p in points)/len(points),sum(p[1] for p in points)/len(points))
        result=[{'node_id':n,'pose':json.loads(p),'state':state,'labels':labels.get(n)} for n,p,state in rows
                if not labeled or n in labels or n in evidence]
        if center:
            result.sort(key=lambda r:(r['node_id'] not in evidence,
                math.hypot(r['pose']['x']-center[0],r['pose']['y']-center[1]) if r['pose'] else float('inf')))
        elif evidence:
            result.sort(key=lambda r:r['node_id'] not in evidence)
        return {'total':len(result),'frames':result[offset:offset+24]}

    @app.get('/api/semantic/frames/{node_id}.jpg',dependencies=[Depends(access)])
    def semantic_frame(node_id: int):
        return Response(frame_image(catalog.semantic,node_id),media_type='image/jpeg',
                        headers={'Cache-Control':'private, max-age=3600'})

    @app.get('/api/camera.jpg',dependencies=[Depends(access)])
    async def camera():
        p = await app.state.bridge.call('preview',timeout=5)
        return Response(base64.b64decode(p['jpeg']), media_type='image/jpeg',
                        headers={'Cache-Control':'no-store','X-Capture-Time':str(p['stamp'])})

    @app.post('/api/places',dependencies=[Depends(access)])
    async def save_place(place: Place, map_fingerprint: str | None = None):
        if map_fingerprint is not None and map_fingerprint != catalog.fingerprint:
            raise RuntimeError('지도가 변경됐습니다. 현재 지도에서 장소를 다시 확인해 주세요.')
        if app.state.manager.active or app.state.conversation.busy:
            raise ValueError('임무 실행 중에는 장소를 변경할 수 없습니다.')
        catalog.save(place)
        return place.model_dump()

    @app.delete('/api/places/{place_id}',dependencies=[Depends(access)])
    async def delete_place(place_id: str, map_fingerprint: str | None = None):
        if map_fingerprint is not None and map_fingerprint != catalog.fingerprint:
            raise RuntimeError('지도가 변경됐습니다. 현재 지도에서 장소를 다시 확인해 주세요.')
        if app.state.manager.active or app.state.conversation.busy:
            raise ValueError('임무 실행 중에는 장소를 변경할 수 없습니다.')
        try:
            catalog.delete(place_id)
        except KeyError:
            raise HTTPException(404, '이미 삭제되었거나 찾을 수 없는 장소입니다.') from None
        return {'deleted': place_id}

    @app.get('/api/current-pose',dependencies=[Depends(access)])
    async def current_pose():
        return await app.state.bridge.call('pose',timeout=6)

    @app.post('/api/missions',dependencies=[Depends(access)])
    async def start(request: MissionRequest):
        place = catalog.places.get(request.place_id)
        return await app.state.conversation.submit(
            (place.name if place else request.category)+' · '+{'navigate':'이동','photograph':'이동 후 촬영','inspect':'현장 분석'}[request.task],
            request.request_key, request.conversation_id, direct=request.model_dump(exclude={'conversation_id'}))

    @app.post('/api/cancel',dependencies=[Depends(access)])
    async def cancel(request: ChatCancellation | MissionControl):
        if isinstance(request, MissionControl):
            return await app.state.manager.cancel(request.mission_id)
        return await app.state.conversation.cancel_operation(request.model_dump())

    @app.post('/api/pause',dependencies=[Depends(access)])
    async def pause(request: MissionControl):
        return await app.state.manager.pause(request.mission_id)

    @app.post('/api/resume',dependencies=[Depends(access)])
    async def resume(request: MissionControl):
        return await app.state.manager.resume(request.mission_id)

    @app.get('/api/photos/{name}',dependencies=[Depends(access)])
    async def photo(name: str):
        if not re.fullmatch(r'[0-9a-f]{32}_[0-9]{1,2}\.jpg',name):
            raise HTTPException(404)
        path = Path(config['data_dir'])/name
        if not path.is_file():
            raise HTTPException(404)
        return FileResponse(path,media_type='image/jpeg',headers={'Cache-Control':'private, max-age=3600'})

    @app.get('/api/conversations', dependencies=[Depends(access)])
    async def conversations(offset: int = Query(0,ge=0), limit: int = Query(40,ge=1,le=100)):
        return app.state.conversation.threads(offset,limit)

    @app.post('/api/conversations/expire', dependencies=[Depends(access)])
    async def expire_conversation(request: SessionExpiration):
        return app.state.conversation.expire_session(request.conversation_id)

    @app.get('/api/chat', dependencies=[Depends(access)])
    async def chat_history(conversation_id: str = 'default', before: str | None = None):
        if not re.fullmatch('[a-zA-Z0-9_-]{1,100}', conversation_id):
            raise ValueError('대화 ID 형식 오류')
        return snapshot_response({**app.state.conversation.message_page(conversation_id,before),
                'conversation':app.state.conversation.thread(conversation_id),
                'missions':app.state.conversation.missions(conversation_id),
                **app.state.conversation.thread_state(conversation_id),
                **app.state.conversation.map_view(conversation_id)})

    @app.post('/api/requests',dependencies=[Depends(access)])
    async def chat(request: ChatRequest):
        if request.reanalyze_mission_id and (request.map_target or request.clarification_id or request.choice_id):
            raise ValueError('저장 사진 판독과 새 지도 요청은 별도로 보내 주세요.')
        return await app.state.conversation.submit(request.text, request.request_key, request.conversation_id,
            direct={'task':'analyze_last','mission_id':request.reanalyze_mission_id} if request.reanalyze_mission_id else None,
            choice={'clarification_id':request.clarification_id,'choice_id':request.choice_id} if request.clarification_id or request.choice_id else None,
            map_target=request.map_target.model_dump() if request.map_target else None)
    @app.post('/api/plans/confirm-destination',dependencies=[Depends(access)])
    async def confirm_destination(request: ReviewedPlan):
        return await app.state.conversation.confirm_destination(request.conversation_id,request.request_key,request.review_id)

    @app.post('/api/plans/replan',dependencies=[Depends(access)])
    async def replan(request: ReviewedPlan):
        return await app.state.conversation.replan_stopped_mission(request.conversation_id,request.request_key,request.review_id)

    @app.post('/api/plans/execute',dependencies=[Depends(access)])
    async def execute_plan(request: ReviewedPlan):
        return await app.state.conversation.execute_plan(request.conversation_id,request.request_key,request.review_id)

    @app.post('/api/plans/revise',dependencies=[Depends(access)])
    async def revise_plan(request: ReviewedPlan):
        return await app.state.conversation.revise_plan(request.conversation_id,request.request_key,request.review_id)

    # UI and API same origin; no permissive CORS or direct ROS bridge exposed.
    assets = ROOT/'web/dist'
    if assets.exists():
        app.mount('/', StaticFiles(directory=assets,html=True), name='web')
    return app


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map-dir',required=True)
    parser.add_argument('--mode',choices=['preview','live'],default='preview')
    parser.add_argument('--service-controls',action='store_true',help='웹에서 명시적으로 주행 준비·시동 요청 허용')
    parser.add_argument('--host',default='127.0.0.1')
    parser.add_argument('--port',type=int,default=8080)
    parser.add_argument('--places-file')
    parser.add_argument('--data-dir',default=str(Path.home()/'ros2_ws/mission_data'))
    parser.add_argument('--image-transport', choices=('compressed', 'raw'), default='compressed')
    parser.add_argument('--image-topic',default='/camera/camera/color/image_raw')
    parser.add_argument('--odom-topic',default='/odom')
    args = parser.parse_args()
    config = vars(args)
    if args.service_controls and args.mode != 'live':
        parser.error('--service-controls는 live 모드에서만 사용할 수 있습니다.')
    config['map_yaml'] = str(Path(args.map_dir).expanduser()/'rtabmap.yaml')
    config['places_file'] = args.places_file or str(Path(args.map_dir).expanduser()/'places.yaml')
    config['data_dir'] = str(Path(args.data_dir).expanduser().resolve())
    config['token'] = os.environ.get('CAMPUS_WEB_TOKEN','')
    if args.host not in ('127.0.0.1','localhost','::1') and not config['token']:
        parser.error('LAN 공개 시 CAMPUS_WEB_TOKEN을 설정하세요.')
    import uvicorn
    uvicorn.run(create_app(config),host=args.host,port=args.port,workers=1,access_log=False)


if __name__ == '__main__':
    main()
