import asyncio
import threading
from types import SimpleNamespace

import pytest

from legacy_intent_grounding import ground_intent
from campus_mission.edge_resources import EdgeResources
from campus_mission.local_ai import LocalModelMemoryError, LocalModelWeightMemoryError, local_request
from test_mission import catalog, config, FakeBridge


def test_checkpoint_resolves_derived_master_profile_and_invalidates_old_pose(config):
    import yaml
    from rover_navigation.startup_pose import load_startup_pose
    c = catalog(config)
    master = c.map_yaml.parent/'master'
    master.mkdir()
    database = master/'rtabmap.db'
    database.write_bytes(b'master DB')
    (c.map_yaml.parent/'profile.yaml').write_text('database: master/rtabmap.db\n')
    b = FakeBridge()
    b.state['stationary'] = True
    e = EdgeResources(b, None, c)
    e.checkpoint(b.state)
    path = c.map_yaml.parent/'ai_resume_pose.yaml'
    saved = yaml.safe_load(path.read_text())
    assert saved['source']['database'] == str(database.resolve())
    assert load_startup_pose(path, database, c.map_yaml)[0]
    # Unhealthy tracking cannot leave a previously valid resume behind.
    b.state['ready'] = False
    e.checkpoint(b.state)
    assert not path.exists()


def test_repeated_ai_handoff_carries_remaining_distance_instead_of_resetting(config):
    import math
    import yaml
    c = catalog(config)
    (c.map_yaml.parent/'rtabmap.db').write_bytes(b'master DB')
    angles = [-1.7+i*3.4/95 for i in range(96)]
    scan = {'frame': 'laser', 'angles': angles, 'ranges': [
        min(5/math.cos(a) if math.cos(a)>0 else -3/math.cos(a),
            3/math.sin(a) if math.sin(a)>0 else -2/math.sin(a)) for a in angles]}
    b = FakeBridge()
    b.state.update(stationary=True, localization={'restored': True, 'remaining_distance_m': 7.})
    e = EdgeResources(b, None, c)
    e.checkpoint(b.state, scan)
    path = c.map_yaml.parent/'ai_resume_pose.yaml'
    saved = yaml.safe_load(path.read_text())
    assert saved['resume_version'] == 1 and saved['distance_budget_m'] == 7.
    b.state['localization']['remaining_distance_m'] = 0.
    e.checkpoint(b.state, scan)
    assert 'resume_version' not in yaml.safe_load(path.read_text())


@pytest.mark.parametrize('remaining', [7., 0., None])
def test_native_registration_initialization_does_not_renew_ai_resume_distance(config, remaining):
    import math
    import yaml
    c = catalog(config)
    (c.map_yaml.parent/'rtabmap.db').write_bytes(b'master DB')
    angles = [-1.7+i*3.4/95 for i in range(96)]
    scan = {'frame': 'laser', 'angles': angles, 'ranges': [
        min(5/math.cos(a) if math.cos(a)>0 else -3/math.cos(a),
            3/math.sin(a) if math.sin(a)>0 else -2/math.sin(a)) for a in angles]}
    b = FakeBridge()
    localization = {'native_registration': True}
    if remaining is not None:
        localization['remaining_distance_m'] = remaining
    b.state.update(stationary=True, localization=localization)
    EdgeResources(b, None, c).checkpoint(b.state, scan)
    saved = yaml.safe_load((c.map_yaml.parent/'ai_resume_pose.yaml').read_text())
    if remaining:
        assert saved['distance_budget_m'] == remaining
    else:
        assert 'resume_version' not in saved


def proposal(place='nuri', task='navigate'):
    return dict(task=task,place_id=place,category='landmark',nearest=True,question='',reply='2분 걸립니다.')


def test_named_place_never_becomes_nearest_or_invented_destination(config):
    places=list(catalog(config).places.values())
    d=ground_intent(proposal(),'누리관으로 가줘',places,[])
    assert d['place_id']=='nuri' and not d['nearest'] and '2분' not in d['reply']
    assert ground_intent(proposal(),'도서관으로 가줘',places,[])['task']=='clarify'
    assert ground_intent(proposal(),'누리관으로 가지 마',places,[])['task']=='cancel'
    d=ground_intent(proposal(task='photograph'),'거기로 가서 사진도 찍어줘',places,[{'role':'user','content':'누리관으로 가줘'}])
    assert d['task']=='photograph' and d['place_id']=='nuri' and not d['nearest']


@pytest.mark.parametrize('gpu_retry', [False, True])
@pytest.mark.parametrize('keep_warm', [False,True])
def test_model_cancel_waits_for_inference_and_eviction(monkeypatch, gpu_retry, keep_warm):
    monkeypatch.setenv('CAMPUS_AI_BATCH', '32')
    async def scenario():
        entered=threading.Event();finish=threading.Event();events=[]
        def rpc(path,body=None,timeout=180):
            if path=='/api/ps':return {'models':[{'name':'fake','size_vram':100}]}
            assert path=='/api/chat'
            if gpu_retry and body['options']['num_batch']==32:
                raise LocalModelMemoryError('allocation failed')
            entered.set();finish.wait(3);events.append('inference_finished')
            return {'done':True,'message':{'content':'{}'}}
        async def evict():events.append('evict')
        monkeypatch.setattr('campus_mission.local_ai.rpc',rpc)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS','8')
        task=asyncio.create_task(local_request({'model':'fake','instructions':'test','input':'test',
            'text':{'format':{'schema':{'type':'object'}}}},keep_warm=keep_warm))
        assert await asyncio.to_thread(entered.wait,2)
        task.cancel();await asyncio.sleep(.01)
        assert not task.done()
        finish.set()
        with pytest.raises(asyncio.CancelledError):await task
        assert events[-2:]==['inference_finished','evict']
    asyncio.run(scenario())


@pytest.mark.parametrize('headers_sent', [False, True])
def test_cancel_interrupts_http_and_keeps_interlock_until_eviction(monkeypatch, headers_sent):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from campus_mission.local_ai import _chat_attempt

    async def scenario():
        entered = threading.Event()
        disconnected = threading.Event()
        evicting = asyncio.Event()
        released = asyncio.Event()

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                self.rfile.read(int(self.headers['Content-Length']))
                if headers_sent:
                    self.send_response(200)
                    self.send_header('Content-Length', '1000')
                    self.send_header('Connection', 'close')
                    self.end_headers()
                    self.wfile.write(b'{"done":')
                    self.wfile.flush()
                entered.set()
                self.connection.settimeout(3)
                if self.connection.recv(1) == b'':
                    disconnected.set()

        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        worker = threading.Thread(target=lambda: server.serve_forever(poll_interval=.01), daemon=True)
        worker.start()
        monkeypatch.setenv('CAMPUS_OLLAMA_URL', f'http://127.0.0.1:{server.server_port}')

        async def evict():
            assert await asyncio.to_thread(disconnected.wait, 1)
            evicting.set()
            await released.wait()

        monkeypatch.setattr('campus_mission.local_ai.evict_models', evict)
        task = asyncio.create_task(_chat_attempt({'model': 'fake'}, keep_warm=True))
        try:
            assert await asyncio.to_thread(entered.wait, 2)
            task.cancel()
            assert await asyncio.to_thread(disconnected.wait, 1)
            await asyncio.wait_for(evicting.wait(), 1)
            assert not task.done()
            # A second cancel must not skip the memory-release barrier.
            task.cancel()
            await asyncio.sleep(0)
            assert not task.done()
            released.set()
            with pytest.raises(asyncio.CancelledError):
                await asyncio.wait_for(task, 1)
        finally:
            released.set()
            await asyncio.gather(task, return_exceptions=True)
            await asyncio.to_thread(server.shutdown)
            server.server_close()
            worker.join(timeout=1)

    asyncio.run(scenario())


@pytest.mark.parametrize('completed', [False, True])
def test_stream_requires_completion_before_leaving_model_warm(monkeypatch, completed):
    import io
    import json
    from unittest.mock import AsyncMock, MagicMock
    from campus_mission import local_ai

    parts = [{'message': {'content': '{"reply":', 'thinking': 'abc'}, 'done': False},
             {'message': {'content': '"ok"}'}, 'done': False}]
    if completed:
        parts.append({'message': {'content': ''}, 'done': True, 'eval_count': 5})
    response = io.BytesIO(b'\n'.join(json.dumps(part).encode() for part in parts))
    response.status = 200
    connection = MagicMock()
    connection.getresponse.return_value.__enter__.return_value = response
    monkeypatch.setattr(local_ai.http.client, 'HTTPConnection', lambda *args, **kw: connection)
    evict = AsyncMock()
    monkeypatch.setattr(local_ai, 'evict_models', evict)
    partial = []
    operation = local_ai._chat_attempt({'model': 'fixture', 'stream': True},
                                       keep_warm=True, on_content=partial.append)
    if completed:
        result = asyncio.run(operation)
        assert result['message']['content'] == '{"reply":"ok"}'
        assert result['eval_count'] == 5 and result['thinking_characters'] == 3
        assert partial == ['{"reply":', '{"reply":"ok"}']
        evict.assert_not_awaited()
    else:
        with pytest.raises(RuntimeError, match='완료되지 않았습니다'):
            asyncio.run(operation)
        evict.assert_awaited_once_with()


def test_request_canceled_before_socket_attachment_closes_late_connection():
    import socket
    from campus_mission.local_ai import _RequestAbort
    abort = _RequestAbort()
    abort.cancel()
    client, server = socket.socketpair()
    try:
        with pytest.raises(OSError):
            abort.attach(client)
        assert server.recv(1) == b''
    finally:
        client.close()
        server.close()


@pytest.mark.parametrize('layers', [[8,8],[99,99]])
def test_memory_failure_retries_same_request_after_eviction(monkeypatch,layers):
    monkeypatch.setenv('CAMPUS_AI_BATCH', '32')
    async def scenario():
        calls=[];events=[];progress=[]
        def rpc(path,body=None,timeout=180):
            if path=='/api/ps':return {'models':[{'name':'same-model','size_vram':100}]}
            calls.append(body);events.append(body['options']['num_gpu'])
            if len(calls)<len(layers):raise LocalModelMemoryError('allocation failed')
            return {'done':True,'message':{'content':'{"reply":"안녕하세요."}'}}
        async def evict():events.append('evict')
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS',str(layers[0]))
        monkeypatch.setattr('campus_mission.local_ai.rpc',rpc)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        result=await local_request({'model':'same-model','instructions':'system','input':'안녕',
            'text':{'format':{'schema':{'type':'object'}}}}, progress=lambda *item: progress.append(item))
        assert events==['evict']+[event for layer in layers for event in (layer,'evict')]
        for index,(call,layer) in enumerate(zip(calls,layers)):
            assert call=={**calls[0],'options':{**calls[0]['options'],'num_gpu':layer,'num_batch':8 if index else 32}}
        assert '안녕하세요.' in result['output'][0]['content'][0]['text']
        assert len(progress)==len(layers)-1
        assert all(phase=='inference' for phase,_ in progress)
        assert 'GPU를 유지' in progress[-1][1]
    asyncio.run(scenario())


@pytest.mark.parametrize('gpu_layers,error,attempts',[
    ('99',LocalModelMemoryError('allocation failed'),2),
    ('8',LocalModelMemoryError('allocation failed'),2),
    ('8',RuntimeError('server offline'),1),
])
def test_retry_is_bounded_and_only_for_memory_failure(monkeypatch,gpu_layers,error,attempts):
    async def scenario():
        calls=[];evictions=[]
        def rpc(path,body=None,timeout=180):
            if path=='/api/ps':return {'models':[{'name':'fake','size_vram':100}]}
            calls.append(body)
            raise error
        async def evict():evictions.append(True)
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS',gpu_layers)
        monkeypatch.setattr('campus_mission.local_ai.rpc',rpc)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        with pytest.raises(type(error),match=str(error)):
            await local_request({'model':'fake','instructions':'system','input':'안녕',
                'text':{'format':{'schema':{'type':'object'}}}})
        assert len(calls)==attempts and len(evictions)==attempts+1
    asyncio.run(scenario())


@pytest.mark.parametrize('detail,expected',[
    ('cudaMalloc failed: out of memory',LocalModelMemoryError),
    ('llama_model_load: error loading model: unable to allocate CUDA0 buffer',LocalModelWeightMemoryError),
    ('model requires more system memory',LocalModelMemoryError),
    ('context length exceeded',RuntimeError),
    ('model not found',RuntimeError),
])
def test_rpc_classifies_memory_errors_without_exposing_provider_body(monkeypatch,detail,expected):
    import io
    from urllib.error import HTTPError
    from campus_mission.local_ai import rpc
    def fail(*args,**kwargs):
        raise HTTPError('http://127.0.0.1',500,'failed',{},io.BytesIO(detail.encode()))
    monkeypatch.setattr('campus_mission.local_ai.urllib.request.urlopen',fail)
    with pytest.raises(expected) as exc:
        rpc('/api/chat',{})
    assert type(exc.value) is expected and detail not in str(exc.value)


@pytest.mark.parametrize('image', [False,True])
def test_gpu_defaults_distinguish_text_and_vision(monkeypatch,image):
    monkeypatch.delenv('CAMPUS_AI_BATCH', raising=False)
    monkeypatch.delenv('CAMPUS_AI_THREADS', raising=False)
    async def scenario():
        seen=[]
        def rpc(path,body=None,timeout=180):
            if path=='/api/ps':return {'models':[{'name':'fake','size_vram':100}]}
            if path=='/api/show':return {'model_info':{'general.architecture':'qwen3vl','qwen3vl.block_count':28}}
            seen.append(body['options']['num_gpu'])
            assert body['options']['num_batch'] == (2 if image else 8)
            assert body['options']['num_thread'] == (4 if image else 2)
            assert body['options']['use_mmap'] is False
            return {'done':True,'message':{'content':'{}'}}
        async def evict():pass
        monkeypatch.delenv('CAMPUS_AI_GPU_LAYERS',raising=False)
        monkeypatch.setattr('campus_mission.local_ai.rpc',rpc)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        monkeypatch.setattr('campus_mission.local_ai.inference_image',lambda value:'image')
        content=[{'type':'input_text','text':'설명해줘'}]
        if image:content.append({'type':'input_image','image_url':'data:image/jpeg;base64,test'})
        await local_request({'model':'fake','instructions':'system','input':[{'role':'user','content':content}],
            'text':{'format':{'schema':{'type':'object'}}}})
        assert seen==[4 if image else 99]
    asyncio.run(scenario())


def test_preload_only_loads_weights_and_retries_smaller_gpu_workspace(monkeypatch):
    monkeypatch.setenv('CAMPUS_AI_BATCH', '32')
    from campus_mission.local_ai import preload_model
    async def run():
        calls=[]
        async def attempt(body,thermal=None,keep_warm=False,on_content=None,verify_gpu=False):
            calls.append(body)
            assert body['messages']==[] and body['options']['num_predict']==0
            assert body['options']['num_gpu']==99 and body['keep_alive']==-1
            assert keep_warm and verify_gpu
            if len(calls)==1:
                raise LocalModelMemoryError('allocation failed')
            return {'done':True,'done_reason':'load'}
        monkeypatch.delenv('CAMPUS_AI_GPU_LAYERS',raising=False)
        monkeypatch.delenv('CAMPUS_AI_KEEP_ALIVE',raising=False)
        monkeypatch.setattr('campus_mission.local_ai._chat_attempt',attempt)
        monkeypatch.setattr('campus_mission.local_ai.rpc',lambda path,body=None,timeout=180: {'models':[]})
        assert (await preload_model('fake'))['done_reason']=='load'
        assert [b['options']['num_batch'] for b in calls]==[32,8]
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS','0')
        with pytest.raises(ValueError,match='GPU'):
            await preload_model('fake')
        assert len(calls)==2
    asyncio.run(run())


def test_resource_handoff_stops_navigation_and_preserves_only_pose_hint(config):
    async def scenario():
        c=catalog(config);(c.map_yaml.parent/'rtabmap.db').write_bytes(b'db')
        events=[];b=FakeBridge();b.state.update(stationary=True,fcu={'connected':True,'armed':True})
        original=b.call
        async def call(op,**kw):
            events.append(op)
            if op=='disarm_vehicle':b.state['fcu']['armed']=False;return {}
            if op=='runtime':return {'nodes':[]}
            if op=='resume_snapshot':return dict(b.state)
            return await original(op,**kw)
        b.call=call
        class Supervisor:
            value='active'
            async def status(self):return self.value
            async def stop(self):
                assert not b.state['fcu']['armed'];events.append('stop');self.value='inactive'
        r=SimpleNamespace(supervisor=Supervisor(),update=lambda *a:None)
        e=EdgeResources(b,r,c);await e.suspend_navigation()
        assert events.index('disarm_vehicle')<events.index('stop') and e.phase=='inference'
        assert (c.map_yaml.parent/'ai_resume_pose.yaml').exists()
        b.state['external_goal']=True
        with pytest.raises(RuntimeError,match='주행 중'):await e.suspend_navigation()
    asyncio.run(scenario())


def test_failed_eviction_blocks_drive_but_can_be_retried(config,monkeypatch):
    async def scenario():
        e=EdgeResources(FakeBridge(),None,catalog(config))
        async def fail():raise RuntimeError('offline')
        monkeypatch.setattr('campus_mission.local_ai.evict_models',fail)
        with pytest.raises(RuntimeError):await e.release()
        assert e.memory_blocked
        async def ok():pass
        monkeypatch.setattr('campus_mission.local_ai.evict_models',ok)
        await e.release();assert not e.memory_blocked
    asyncio.run(scenario())


def test_local_vision_analyzes_latest_frame_and_discloses_scope(monkeypatch):
    import json
    from campus_mission.ai import AI
    async def scenario():
        ai=AI();ai.provider='ollama';seen=[]
        async def response(payload):
            seen.append(payload)
            return {'output':[{'type':'message','content':[{'type':'output_text','text':json.dumps(
                {'verdict':'uncertain','summary':'표지판이 가려져 있습니다. 표지판이 가려져 있습니다.','evidence':['표지판이 가려져 있습니다.']*2,'limitations':['표지판이 가려져 있습니다.']})}]}]}
        ai.request=response
        photos=[{'stamp':2,'jpeg':'latest'},{'stamp':1,'jpeg':'older'}]
        result=await ai.analyze('영업 중인가요?','장소',photos)
        images=[c for c in seen[0]['input'][0]['content'] if c['type']=='input_image']
        assert len(images)==1 and images[0]['image_url'].endswith('latest')
        assert len(photos)==2 and '최근 1장' in result['limitations'][-1]
        assert result['summary']=='표지판이 가려져 있습니다.' and len(result['evidence'])==1
        assert result['limitations']==['저장된 사진 중 가장 최근 1장을 기준으로 분석했습니다.']
    asyncio.run(scenario())


def test_dialogue_roles_are_preserved_for_local_model(monkeypatch):
    import json
    async def scenario():
        seen=[]
        def rpc(path,body=None,timeout=180):
            if path=='/api/ps':return {'models':[{'name':'fake','size_vram':100}]}
            seen.append(body)
            return {'done':True,'message':{'content':json.dumps({'reply':'네, 말씀해 주세요.'})}}
        async def evict():pass
        monkeypatch.setattr('campus_mission.local_ai.rpc',rpc)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        history=[{'role':'user','content':'누리관 얘기야'},
                 {'role':'assistant','content':'네, 누리관이군요.'},
                 {'role':'user','content':'거기로 가줘'}]
        await local_request({'model':'fake','instructions':'system','input':history,
            'text':{'format':{'schema':{'type':'object'}}}})
        assert seen[0]['messages'][1:]==history
    asyncio.run(scenario())


def test_chat_retains_natural_reply_without_destination_or_motion_fields():
    data=proposal(task='chat')
    data['reply']='안녕하세요! 무엇을 도와드릴까요?'
    result=ground_intent(data,'안녕',[],[])
    assert result['reply']==data['reply']
    assert result['task']=='chat' and result['place_id']=='' and not result['nearest']


def test_clarification_does_not_leak_catalogue_or_offer_unrelated_places():
    data=proposal(task='clarify')
    data['reply']='등록된 장소는 누리관, 웅비관입니다. 이 중 하나를 선택해 주세요.'
    result=ground_intent(data,'카페로 가줘',[],[])
    assert '등록' not in result['reply'] and '웅비관' not in result['reply']
    assert '근처' in result['reply'] and result['place_id']==''
    explicit=ground_intent(data,'등록된 장소 목록을 알려줘',[],[])
    assert explicit['reply']==data['reply']


def test_unverified_model_completion_is_routed_to_system_status():
    data=proposal(task='chat');data['reply']='누리관에 도착했습니다.'
    result=ground_intent(data,'도착했어?',[],[])
    assert result['task']=='status' and result['place_id']==''


def test_warm_text_reuses_model_without_eviction(monkeypatch):
    async def scenario():
        seen=[];evictions=[]
        def rpc(path,body=None,timeout=180):
            if path=='/api/ps':return {'models':[{'name':'same','size_vram':100}]}
            seen.append(body)
            return {'done':True,'message':{'content':'{}'}}
        async def evict():evictions.append(True)
        monkeypatch.setattr('campus_mission.local_ai.rpc',rpc)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        payload={'model':'same','instructions':'test','input':'test','text':{'format':{'schema':{'type':'object'}}}}
        await local_request(payload,keep_warm=True)
        assert seen[0]['keep_alive']==-1 and not evictions
    asyncio.run(scenario())


def test_cpu_only_configuration_is_rejected_without_request(monkeypatch):
    monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS','0')
    def rpc(*args,**kwargs):pytest.fail('CPU-only configuration must never send inference')
    monkeypatch.setattr('campus_mission.local_ai.rpc',rpc)
    with pytest.raises(ValueError,match='GPU'):
        asyncio.run(local_request({'model':'fake','instructions':'test','input':'test',
            'text':{'format':{'schema':{'type':'object'}}}}))


def test_actual_cpu_runner_is_aborted_without_cpu_fallback(monkeypatch):
    monkeypatch.setenv('CAMPUS_AI_BATCH', '32')
    from campus_mission.local_ai import _active_abort
    async def run():
        calls=[];stopped=[]
        class Socket:
            def __init__(self):self.finish=threading.Event()
            def shutdown(self,*args):self.finish.set();stopped.append(True)
            def close(self):pass
        def rpc(path,body=None,timeout=180):
            if path=='/api/ps':return {'models':[{'name':'fake','size_vram':0}]}
            calls.append(body)
            connection=Socket();_active_abort.get().attach(connection)
            assert connection.finish.wait(2)
            return {'done':True,'message':{'content':'{}'}}
        async def evict():pass
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS','99')
        monkeypatch.setattr('campus_mission.local_ai.rpc',rpc)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        with pytest.raises(LocalModelMemoryError,match='GPU'):
            await local_request({'model':'fake','instructions':'test','input':'test',
                'text':{'format':{'schema':{'type':'object'}}}},interactive=True)
        assert len(calls)==2 and len(stopped)==2
        assert all(body['options']['num_gpu']==99 for body in calls)
        assert [body['options']['num_batch'] for body in calls]==[32,8]
    asyncio.run(run())


def test_interactive_response_deadline_waits_for_abort_cleanup(monkeypatch):
    async def run():
        cleanup=[]
        async def attempt(*args,**kwargs):
            try:await asyncio.sleep(5)
            finally:cleanup.append(True)
        async def evict():pass
        monkeypatch.setenv('CAMPUS_AI_RESPONSE_TIMEOUT','.01')
        monkeypatch.setattr('campus_mission.local_ai._chat_attempt',attempt)
        monkeypatch.setattr('campus_mission.local_ai.evict_models',evict)
        with pytest.raises(RuntimeError,match='지연'):
            await local_request({'model':'fake','instructions':'test','input':'test',
                'text':{'format':{'schema':{'type':'object'}}}},interactive=True)
        assert cleanup==[True]
    asyncio.run(run())


@pytest.mark.parametrize('first_is_preload',[False,True])
def test_weight_allocation_retry_and_reuse_only_while_resident(monkeypatch,first_is_preload):
    monkeypatch.setenv('CAMPUS_AI_BATCH', '32')
    from campus_mission import local_ai
    async def run():
        resident=[]
        calls=[]
        lookups=[]
        def rpc(path,body=None,timeout=180):
            if path=='/api/ps':
                return {'models':list(resident)}
            if path=='/api/show':
                lookups.append(body['model'])
                return {'model_info':{'general.architecture':'exaone','exaone.block_count':30}}
            if path=='/api/generate':
                resident.clear()
                return {}
            assert path=='/api/chat'
            model=body['model']
            options=body['options']
            calls.append((model,options['num_gpu'],options['num_batch'],options['num_ctx']))
            if options['num_gpu']==99:
                raise LocalModelWeightMemoryError('model weights')
            resident[:]=[{'name':model,'size_vram':100,'digest':'blob','context_length':options['num_ctx']}]
            return {'done':True,'message':{'content':'{}'}}
        monkeypatch.setattr(local_ai,'rpc',rpc)
        monkeypatch.setattr(local_ai,'_warm_allocation',None)
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS','99')
        monkeypatch.setenv('CAMPUS_AI_CONTEXT','2048')
        request={'model':'sample','instructions':'system','input':'hi',
                 'text':{'format':{'schema':{'type':'object'}}}}
        if first_is_preload:
            await local_ai.preload_model('sample')
        else:
            await local_request(request,keep_warm=True,interactive=True)
        await local_request({**request,'_max_tokens':200},keep_warm=True,interactive=True)
        assert calls==[('sample',99,32,2048),('sample',20,8,2048),('sample',20,8,2048)]
        assert lookups==['sample']
        # External keep_alive expiry clears reuse even without an app-side eviction.
        resident.clear()
        await local_request(request,keep_warm=True)
        assert calls[-2:]==[('sample',99,32,2048),('sample',20,8,2048)]
        monkeypatch.setenv('CAMPUS_AI_CONTEXT','3072')
        await local_ai.preload_model('sample')
        assert calls[-2:]==[('sample',99,32,3072),('sample',20,8,3072)]
        await local_ai.evict_models()
        assert local_ai._warm_allocation is None and not resident
    asyncio.run(run())


@pytest.mark.parametrize('kind', ['text', 'preload'])
@pytest.mark.parametrize('profile', [None, (32, 4), (1, 1), (128, 6)])
def test_jetson_profile_reaches_all_local_model_requests(monkeypatch, kind, profile):
    from campus_mission import local_ai
    async def run():
        calls = []
        expected_batch, expected_threads = profile or (8, 2)
        for name, value in [('CAMPUS_AI_BATCH', expected_batch), ('CAMPUS_AI_THREADS', expected_threads)]:
            if profile is None:
                monkeypatch.delenv(name, raising=False)
            else:
                monkeypatch.setenv(name, str(value))
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS', '99')
        monkeypatch.setattr(local_ai, '_warm_allocation', None)
        monkeypatch.setattr(local_ai, 'rpc', lambda *args, **kwargs: {'models': []})
        monkeypatch.setattr(local_ai, 'inference_image', lambda _: 'fake-image')

        async def attempt(body, thermal=None, keep_warm=False, on_content=None, verify_gpu=False):
            calls.append(body)
            assert verify_gpu and keep_warm
            assert body['options']['num_gpu'] == 99
            assert body['options']['num_batch'] == expected_batch
            assert body['options']['num_thread'] == expected_threads
            return {'done': True, 'done_reason': 'load' if kind == 'preload' else 'stop',
                    'message': {'content': '{}'}}

        monkeypatch.setattr(local_ai, '_chat_attempt', attempt)
        if kind == 'preload':
            await local_ai.preload_model('fake')
            assert calls[0]['messages'] == [] and calls[0]['options']['num_predict'] == 0
        else:
            content = [{'type': 'input_text', 'text': 'test'}]
            if kind == 'vision':
                content.append({'type': 'input_image', 'image_url': 'unused-test-image'})
            await local_request({'model': 'fake', 'instructions': 'test',
                'input': [{'role': 'user', 'content': content}],
                'text': {'format': {'schema': {'type': 'object'}}}}, keep_warm=True)
        assert len(calls) == 1
    asyncio.run(run())


@pytest.mark.parametrize('name,value', [
    ('CAMPUS_AI_BATCH', '0'), ('CAMPUS_AI_BATCH', '-1'), ('CAMPUS_AI_BATCH', '129'),
    ('CAMPUS_AI_BATCH', '8.5'), ('CAMPUS_AI_BATCH', ''),
    ('CAMPUS_AI_THREADS', '0'), ('CAMPUS_AI_THREADS', '-1'), ('CAMPUS_AI_THREADS', '7'),
    ('CAMPUS_AI_THREADS', 'auto'), ('CAMPUS_AI_THREADS', '2_0'),
])
@pytest.mark.parametrize('preload', [False, True])
def test_invalid_jetson_profile_is_rejected_before_model_access(monkeypatch, name, value, preload):
    from campus_mission import local_ai
    monkeypatch.setenv(name, value)
    def forbidden(*args, **kwargs):
        pytest.fail('Invalid settings must not access the model server')
    monkeypatch.setattr(local_ai, 'rpc', forbidden)
    with pytest.raises(ValueError, match=name):
        asyncio.run(local_ai.preload_model('fake') if preload else local_request({
            'model': 'fake', 'instructions': 'test', 'input': 'test',
            'text': {'format': {'schema': {'type': 'object'}}}}))


@pytest.mark.parametrize('batch,expected', [(32, [32, 8]), (8, [8, 4]), (4, [4, 2]), (2, [2, 1]), (1, [1])])
def test_workspace_retry_is_effective_and_never_reduces_gpu_layers(monkeypatch, batch, expected):
    from campus_mission import local_ai
    async def run():
        seen = []
        monkeypatch.setenv('CAMPUS_AI_BATCH', str(batch))
        monkeypatch.setenv('CAMPUS_AI_THREADS', '2')
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS', '99')
        monkeypatch.setattr(local_ai, '_warm_allocation', None)
        monkeypatch.setattr(local_ai, 'rpc', lambda *args, **kwargs: {'models': []})

        async def attempt(body, *args, **kwargs):
            seen.append(body['options'])
            if len(seen) == 1:
                raise LocalModelMemoryError('workspace')
            return {'done': True}

        monkeypatch.setattr(local_ai, '_chat_attempt', attempt)
        if batch == 1:
            with pytest.raises(LocalModelMemoryError, match='workspace'):
                await local_ai.preload_model('fake')
        else:
            await local_ai.preload_model('fake')
        assert [options['num_batch'] for options in seen] == expected
        assert all(options['num_gpu'] == 99 and options['num_thread'] == 2 for options in seen)
    asyncio.run(run())


@pytest.mark.parametrize('batch,blocks,expected', [
    (8, 30, [(99, 8), (20, 4)]),
    (1, 30, [(99, 1), (20, 1)]),
    (8, None, [(99, 8), (99, 4)]),
    (1, None, [(99, 1)]),
])
def test_weight_retry_remains_effective_with_small_batches(monkeypatch, batch, blocks, expected):
    from campus_mission import local_ai
    async def run():
        seen = []
        monkeypatch.setenv('CAMPUS_AI_BATCH', str(batch))
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS', '99')
        monkeypatch.setattr(local_ai, '_warm_allocation', None)
        def rpc(path, *args, **kwargs):
            return ({'models': []} if path == '/api/ps' else
                    {'model_info': {'general.architecture': 'exaone', 'exaone.block_count': blocks}})
        monkeypatch.setattr(local_ai, 'rpc', rpc)

        async def attempt(body, *args, **kwargs):
            seen.append((body['options']['num_gpu'], body['options']['num_batch']))
            if len(seen) == 1:
                raise LocalModelWeightMemoryError('weights')
            return {'done': True}

        monkeypatch.setattr(local_ai, '_chat_attempt', attempt)
        if len(expected) == 1:
            with pytest.raises(LocalModelWeightMemoryError, match='weights'):
                await local_ai.preload_model('fake')
        else:
            await local_ai.preload_model('fake')
        assert seen == expected and all(layers > 0 for layers, _ in seen)
    asyncio.run(run())


@pytest.mark.parametrize('blocks,layers', [(1, 1), (3, 1), (8, 2), (28, 4)])
def test_vision_profile_preserves_image_and_request_with_partial_gpu(monkeypatch, blocks, layers):
    import base64
    import io
    from PIL import Image
    from campus_mission import local_ai
    async def run():
        calls = []
        out = io.BytesIO()
        Image.new('RGB', (1280, 720), 'gray').save(out, format='JPEG')
        data_url = 'data:image/jpeg;base64,'+base64.b64encode(out.getvalue()).decode()
        unchanged_image = local_ai.inference_image(data_url)
        def rpc(path, body=None, timeout=180):
            if path == '/api/show':
                return {'model_info': {'general.architecture': 'qwen3vl', 'qwen3vl.block_count': blocks}}
            if path == '/api/ps':
                return {'models': [{'name': 'vision', 'size_vram': 100}]}
            assert path == '/api/chat'
            calls.append(body)
            return {'done': True, 'message': {'content': '{}'}}
        async def evict():
            pass
        monkeypatch.setenv('CAMPUS_AI_GPU_LAYERS', '99')
        monkeypatch.setenv('CAMPUS_AI_BATCH', '128')
        monkeypatch.setenv('CAMPUS_AI_THREADS', '6')
        monkeypatch.setenv('CAMPUS_AI_CONTEXT', '3072')
        monkeypatch.setattr(local_ai, 'rpc', rpc)
        monkeypatch.setattr(local_ai, 'evict_models', evict)
        text = '사진에서 확인할 수 있는 사실만 설명해 주세요.'
        await local_request({'model': 'vision', 'instructions': 'same system instructions', '_max_tokens': 333,
            'input': [{'role': 'user', 'content': [{'type': 'input_text', 'text': text},
                      {'type': 'input_image', 'image_url': data_url}]}],
            'text': {'format': {'schema': {'type': 'object'}}}})
        assert len(calls) == 1
        body = calls[0]
        assert body['options'] == {'num_ctx': 3072, 'num_predict': 333, 'temperature': 0,
            'num_thread': 4, 'num_gpu': layers, 'num_batch': 2, 'use_mmap': False}
        assert 0 < layers < blocks+1
        assert body['messages'] == [{'role': 'system', 'content': 'same system instructions'},
                                   {'role': 'user', 'content': text, 'images': [unchanged_image]}]
        with Image.open(io.BytesIO(base64.b64decode(body['messages'][1]['images'][0]))) as image:
            assert image.size == (672, 378)
        # Vision does not mutate the separately configured text profile.
        assert local_ai.model_options()['num_gpu'] == 99
        assert local_ai.model_options()['num_batch'] == 128
        assert local_ai.model_options()['num_thread'] == 6
    asyncio.run(run())


def test_vision_jpeg_keeps_full_decode_before_resizing():
    import base64
    import io
    from PIL import Image
    from campus_mission.local_ai import inference_image

    photo = io.BytesIO()
    Image.effect_noise((2816, 192), 32).convert('RGB').save(photo, format='JPEG')
    photo.seek(0)
    with Image.open(photo) as source:
        expected = source.convert('RGB')
    expected.thumbnail((672, 672))
    encoded = io.BytesIO()
    expected.save(encoded, format='JPEG', quality=85)
    data_url = 'data:image/jpeg;base64,' + base64.b64encode(photo.getvalue()).decode()
    assert base64.b64decode(inference_image(data_url)) == encoded.getvalue()


@pytest.mark.parametrize('blocks', [None, 0, -1, True, '28'])
def test_unknown_vision_block_count_cannot_fall_back_to_full_gpu_or_cpu(monkeypatch, blocks):
    from campus_mission import local_ai
    def rpc(path, body=None, timeout=180):
        assert path == '/api/show', 'Invalid VLM metadata must prevent model loading'
        return {'model_info': {'general.architecture': 'qwen3vl', 'qwen3vl.block_count': blocks}}
    monkeypatch.setattr(local_ai, 'rpc', rpc)
    monkeypatch.setattr(local_ai, 'inference_image', lambda _: 'fake-image')
    with pytest.raises(RuntimeError, match='레이어 구성'):
        asyncio.run(local_request({'model': 'vision', 'instructions': 'same',
            'input': [{'role': 'user', 'content': [{'type': 'input_text', 'text': 'same question'},
                      {'type': 'input_image', 'image_url': 'unused'}]}],
            'text': {'format': {'schema': {'type': 'object'}}}}))


@pytest.mark.parametrize('protection', ['power', 'temperature', 'cancel'])
def test_vision_protection_stops_without_retry(monkeypatch, protection):
    from campus_mission import local_ai
    from campus_mission.thermal import ThermalLimit
    async def run():
        attempts = []
        def rpc(path, body=None, timeout=180):
            assert path == '/api/show'
            return {'model_info': {'general.architecture': 'qwen3vl', 'qwen3vl.block_count': 28}}
        async def evict():
            pass
        async def attempt(body, *args, **kwargs):
            assert kwargs['verify_gpu'] is True
            attempts.append(body['options'])
            if protection == 'cancel':
                raise asyncio.CancelledError
            raise ThermalLimit(protection+' protection')
        monkeypatch.setattr(local_ai, 'rpc', rpc)
        monkeypatch.setattr(local_ai, 'evict_models', evict)
        monkeypatch.setattr(local_ai, '_chat_attempt', attempt)
        monkeypatch.setattr(local_ai, 'inference_image', lambda _: 'fake-image')
        with pytest.raises(asyncio.CancelledError if protection == 'cancel' else ThermalLimit):
            await local_request({'model': 'vision', 'instructions': 'same',
                'input': [{'role': 'user', 'content': [{'type': 'input_text', 'text': 'same question'},
                          {'type': 'input_image', 'image_url': 'unused'}]}],
                'text': {'format': {'schema': {'type': 'object'}}}})
        assert len(attempts) == 1
        assert attempts[0]['num_gpu'] == 4 and attempts[0]['num_batch'] == 2 and attempts[0]['num_thread'] == 4
    asyncio.run(run())


def test_quick_overview_uses_compact_image_only_on_supported_local_model(monkeypatch):
    from campus_mission import local_ai
    edges, batches = [], []
    monkeypatch.setattr(local_ai, 'inference_image',lambda url, max_edge=672: edges.append(max_edge) or 'image')
    async def options(model,limit,require_vision=False):
        if require_vision and model=='missing':
            raise RuntimeError('unavailable')
        return {**local_ai.model_options(limit),'num_batch':2}
    async def run(body,*args,**kwargs):
        batches.append(body['options']['num_batch'])
        return {'message':{'content':'{}'},'done':True},body['options']
    monkeypatch.setattr(local_ai,'_vision_options',options)
    monkeypatch.setattr(local_ai,'_gpu_request',run)
    monkeypatch.setenv('CAMPUS_AI_BATCH','8')
    payload={'model':'qwen3-vl:2b-instruct','instructions':'read','input':[{'role':'user','content':[
        {'type':'input_image','image_url':'one'}]}], 'text':{'format':{'schema':{'type':'object'}}}}
    for preferred,quick in [('qwen3.5:2b-q4_K_M',True),('missing',True),('qwen3.5:2b-q4_K_M',False)]:
        asyncio.run(local_ai.local_request({**payload,'_preferred_vision_model':preferred,'_overview_vision':quick}))
    assert edges==[320,672,672] and batches==[8,2,2]
